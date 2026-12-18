import ast
from binascii import crc_hqx
from pathlib import Path
from subprocess import run
import sys
from types import SimpleNamespace as Obj
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'ros2_ws/src'
PKG = SRC / 'rds_control'
sys.path.insert(0, str(PKG))
from rds_control.control import Gate, Intent
from rds_control.response import Response, SimArm
from rds_control.telemetry import PAYLOAD, Stream

FLEET = yaml.safe_load((PKG / 'config/fleet.yaml').read_text())
T = 1_000_000_000


def make(name='bucket', **kwargs):
    cfg = FLEET[name + '_excavator'].copy()
    cfg.pop('serial_port')
    return Gate(**{**cfg, **kwargs})


def joy(stamp=T, buttons=(1, 1), axes=(1, 0, -1, 0, 0, 0)):
    sec, nanosec = divmod(stamp, T)
    return Obj(header=Obj(stamp=Obj(sec=sec, nanosec=nanosec)), buttons=buttons, axes=axes)


def test_fleet_isolation_and_hammer():
    a, b = make(), make('breaker')
    a.accept(joy(), T, 0)
    assert not b.sample(T, 0).enabled
    b.accept(joy(), T, 0)
    assert a.sample(T, 1).enabled and not a.sample(T, 1).strike
    assert b.sample(T, 1).strike
    b.accept(joy(T+1, buttons=(0, 1)), T+1, 1)
    assert b.sample(T+1, 2) == Intent()


@pytest.mark.parametrize('bad', [joy(T+1, axes=[0]), joy(T+1, buttons=()),
    joy(T+1, axes=[float('nan')]*6), joy(T+1, axes=[1.01]*6),
    joy(T+2), joy(T-1), joy(T)])
def test_reject_and_clear(bad):
    gate = make()
    gate.accept(joy(), T, 0)
    gate.accept(bad, T+1, 1)
    assert gate.sample(T+1, 2) == Intent()


@pytest.mark.parametrize('now,steady', [(T, 200_000_000), (T+200_000_000, 1), (T-1, 1)])
def test_timeout(now, steady):
    gate = make()
    gate.accept(joy(), T, 0)
    assert gate.sample(now, steady) == Intent()


def test_map():
    gate = make(axes=[1, 0, 2, 3, 4, 5], signs=[-1, 1, 1, 1, 1, 1])
    gate.accept(joy(axes=[0.03, 1, 0.525, -0.525, 1, -1]), T, 0)
    assert gate.sample(T, 0).values == pytest.approx((-1, 0, 0.5, -0.5, 1, -1))


def test_delta_arm_bucket_order():
    msg = joy()
    msg.mslewcmd, msg.mboomcmd, msg.mbucketcmd, msg.marmcmd = 0., 0., 1., -1.
    msg.mlefttravelcmd = msg.mrighttravelcmd = 0.
    msg.menableautonav = 1.
    gate = make('breaker', source='delta')
    gate.accept(msg, T, 0)
    assert gate.current.values[2:4] == (-1, 1)
    assert not gate.current.strike


@pytest.mark.parametrize('cfg', [dict(axes=[1]*6), dict(deadman=1), dict(signs=[0]*6),
                                dict(timeout_ms=0), dict(attachment='other')])
def test_bad_config(cfg):
    with pytest.raises(ValueError):
        make(**cfg)


def test_curve_and_stop():
    profile = yaml.safe_load((PKG / 'config/response_example.yaml').read_text())
    arm = SimArm(profile)
    msg = Obj(enabled=True, slew=0, boom=1, arm=0, tool=-1)
    v = arm.step(msg, 0, 0.1)
    assert 0 < v[1] < 0.2 and -0.6 < v[3] < 0
    assert arm.step(msg, 200_000_000, 0.1) == (0,)*4
    assert Response([(-1,-0.2),(0,0),(1,0.5)], 0).step(-0.5, 0.1) == -0.1
    with pytest.raises(ValueError):
        Response([(-1,0),(0,1),(1,1)], 0)


def test_mcu_to_python(tmp_path):
    binary = tmp_path / 'pack'
    run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT),
         '-x', 'c', '-', '-o', binary], input=b"""
#include <stdio.h>
#include "firmware/stm32/rds_frame.h"
int main(void) {
    uint16_t adc[] = {0,123,4095,4,5,6};
    uint8_t b[RDS_FRAME_SIZE];
    unsigned n = rds_pack(b, 0xffffffff, 123456, adc);
    fwrite(b, 1, n, stdout);
    adc[0] = 4096;
    return rds_pack(b, 0, 0, adc) != 0;
}""", check=True)
    packet = run([binary], capture_output=True, check=True).stdout
    expected = [(0xffffffff, 123456, [0, 123, 4095], [4, 5, 6])]
    for i in range(len(packet)+1):
        s = Stream()
        assert s.feed(packet[:i]) + s.feed(packet[i:]) == expected
    bad = PAYLOAD.pack(b'RDS1', 0, 0, *([4096]*6))
    s = Stream()
    assert s.feed(b'junk' + bad + crc_hqx(bad, 65535).to_bytes(2, 'little') +
                  packet[:-1] + bytes([packet[-1] ^ 1]) + packet*2) == expected*2
    assert s.invalid == 2


def test_opera_binding(tmp_path):
    binary = tmp_path / 'bind'
    run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
         '-I', str(SRC/'rds_hardware/src'), '-x', 'c++', '-', '-o', binary], input=b"""
#include "bindings.hpp"
#include <cassert>
using namespace rds_hardware;
int main(){
  Names req{"boom","tool"};
  Values q(2),v(2);
  auto *original = q.data();
  assert(bind_state(req, {"tool","extra","boom"}, {1,3,2}, {4,6,5}, q,v));
  assert(q.data()==original && q[0]==2 && v[1]==4);
  assert(!bind_state(req, {"boom","boom"}, {0,0}, {0,0}, q,v));
  assert(!bind_state(req, {"boom","arm"}, {0,0}, {0,0}, q,v));
  assert(!bind_state(req, req, {0,0}, {1}, q,v));
  assert(!bind_state(req, req, {0,NAN}, {1,2}, q,v));
  assert(q[0]==2 && v[1]==4);
}""", check=True)
    run([binary], check=True)


def test_layout():
    for p in SRC.glob('*/*.xml'):
        ET.parse(p)
    for p in SRC.rglob('*.xacro'):
        ET.parse(p)
    for p in SRC.rglob('*.py'):
        ast.parse(p.read_text())
    for p in SRC.glob('*/package.xml'):
        assert ET.parse(p).findtext('name') == p.parent.name
    for p in SRC.rglob('*.yaml'):
        assert yaml.safe_load(p.read_text())
