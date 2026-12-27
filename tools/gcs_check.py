#!/usr/bin/env python3
"""End-to-end ground-station session against the SITL, using pymavlink as an independent MAVLink
implementation. Exits non-zero on the first failure.

    pip install pymavlink
    firmware/sitl --speedup 10 &          # sends to 127.0.0.1:14550
    python3 tools/gcs_check.py [port]      # default 14550; must match the SITL's --gcs port

Covers: heartbeat, parameter list / set / range refusal, fence upload + download + enable,
onboard lane planning over the fence (MAV_CMD_USER_1), mission download, explicit mission upload
(terrain frame) round trip, arm, take off, Auto spray mission to the end, RTL, landing, disarm.
"""
import math
import sys
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

LAT0, LON0 = 23.8580, 90.2667          # SITL origin
MODE = {'STABILIZE': 0, 'ALTHOLD': 1, 'LOITER': 2, 'RTL': 3, 'LAND': 4, 'AUTO': 5}


def ll(n, e):
    """local metres -> lat/lon * 1e7 (small offsets; good to mm here)"""
    lat = LAT0 + n / 6378137.0 * 180 / math.pi
    lon = LON0 + e / (6378137.0 * math.cos(math.radians(LAT0))) * 180 / math.pi
    return int(round(lat * 1e7)), int(round(lon * 1e7))


class Fail(Exception):
    pass


def check(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        raise Fail(what)


texts = []


def recv(m, types, timeout=5.0, cond=None):
    end = time.time() + timeout
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.get_type() == 'STATUSTEXT':
            texts.append(msg.text)
            print('       [FC] ' + msg.text)
        if msg.get_type() in types and (cond is None or cond(msg)):
            return msg
    return None


def command(m, cmd, *p, timeout=3.0):
    p = list(p) + [0] * (7 - len(p))
    m.mav.command_long_send(1, 1, cmd, 0, *p)
    a = recv(m, ['COMMAND_ACK'], timeout, lambda x: x.command == cmd)
    return None if a is None else a.result


def upload(m, items, mtype):
    m.mav.mission_count_send(1, 1, len(items), mtype)
    while True:
        r = recv(m, ['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], 5.0)
        if r is None:
            return None
        if r.get_type() == 'MISSION_ACK':
            return r.type
        it = items[r.seq]
        m.mav.mission_item_int_send(1, 1, r.seq, it[0], it[1], 0, 1, it[2], it[3], 0, 0, it[4], it[5], it[6], mtype)


def download(m, mtype):
    m.mav.mission_request_list_send(1, 1, mtype)
    c = recv(m, ['MISSION_COUNT'], 3.0)
    if c is None:
        return None
    out = []
    for s in range(c.count):
        m.mav.mission_request_int_send(1, 1, s, mtype)
        it = recv(m, ['MISSION_ITEM_INT'], 3.0, lambda x, s=s: x.seq == s)
        if it is None:
            return None
        out.append(it)
    m.mav.mission_ack_send(1, 1, 0, mtype)
    return out


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 14550
    m = mavutil.mavlink_connection('udpin:127.0.0.1:%d' % port, source_system=255, source_component=190,
                                   dialect='ardupilotmega')
    print('waiting for the SITL heartbeat ...')
    hb = recv(m, ['HEARTBEAT'], 15.0)
    check(hb is not None and hb.type == mav.MAV_TYPE_QUADROTOR, 'heartbeat from a quadrotor')
    m.target_system, m.target_component = 1, 1
    m.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    # ---- parameters
    m.mav.param_request_list_send(1, 1)
    params = {}
    while True:
        p = recv(m, ['PARAM_VALUE'], 2.0)
        if p is None:
            break
        params[p.param_id] = p.param_value
        if len(params) == p.param_count:
            break
    check(len(params) >= 25 and 'FENCE_ENABLE' in params and 'SPRAY_RATE' in params,
          'parameter list: %d parameters' % len(params))
    m.mav.param_set_send(1, 1, b'FENCE_ALT_MAX', 25.0, mav.MAV_PARAM_TYPE_REAL32)
    p = recv(m, ['PARAM_VALUE'], 2.0, lambda x: x.param_id == 'FENCE_ALT_MAX')
    check(p is not None and abs(p.param_value - 25.0) < 1e-6, 'set FENCE_ALT_MAX = 25')
    m.mav.param_set_send(1, 1, b'RTL_ALT', 500.0, mav.MAV_PARAM_TYPE_REAL32)
    p = recv(m, ['PARAM_VALUE'], 2.0, lambda x: x.param_id == 'RTL_ALT')
    check(p is not None and p.param_value == params['RTL_ALT'], 'RTL_ALT = 500 refused, still %.0f' % params['RTL_ALT'])

    # ---- fence: the field (a 50 x 36 m quadrilateral, home just outside its corner) + a no-fly hut
    field = [(8, -18), (58, -14), (60, 18), (6, 20)]
    hut = [(30, -2), (36, -2), (36, 4), (30, 4)]
    fence_items = []
    for poly, cmd in ((field, mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION), (hut, mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)):
        for n, e in poly:
            lat, lon = ll(n, e)
            fence_items.append((mav.MAV_FRAME_GLOBAL_INT, cmd, len(poly), 0, lat, lon, 0.0))
    check(upload(m, fence_items, mav.MAV_MISSION_TYPE_FENCE) == mav.MAV_MISSION_ACCEPTED, 'fence upload accepted')
    back = download(m, mav.MAV_MISSION_TYPE_FENCE)
    same = back is not None and len(back) == len(fence_items) and all(
        abs(b.x - f[4]) <= 2 and abs(b.y - f[5]) <= 2 and b.command == f[1] for b, f in zip(back, fence_items))
    check(same, 'fence download matches (%d vertices, within 2e-7 deg)' % len(fence_items))

    # home is outside this field, so it is only a planning polygon here; enable just the ceiling
    m.mav.param_set_send(1, 1, b'FENCE_ENABLE', 2.0, mav.MAV_PARAM_TYPE_REAL32)
    check(recv(m, ['PARAM_VALUE'], 2.0, lambda x: x.param_id == 'FENCE_ENABLE') is not None, 'ceiling fence on')

    # ---- explicit mission upload (terrain frame) and round trip
    wps = [(10, 0), (30, 0), (30, 4), (10, 4)]
    items = [(mav.MAV_FRAME_MISSION, mav.MAV_CMD_DO_CHANGE_SPEED, 1, 4.0, 0, 0, 0.0)]
    for i, (n, e) in enumerate(wps):
        items.append((mav.MAV_FRAME_MISSION, mav.MAV_CMD_DO_SPRAYER, 1 if i % 2 else 0, 0, 0, 0, 0.0))
        lat, lon = ll(n, e)
        items.append((mav.MAV_FRAME_GLOBAL_TERRAIN_ALT_INT, mav.MAV_CMD_NAV_WAYPOINT, 0, 0, lat, lon, 2.5))
    check(upload(m, items, mav.MAV_MISSION_TYPE_MISSION) == mav.MAV_MISSION_ACCEPTED, 'mission upload (terrain frame) accepted')
    back = download(m, mav.MAV_MISSION_TYPE_MISSION)
    navs = [b for b in back or [] if b.command == mav.MAV_CMD_NAV_WAYPOINT]
    check(len(navs) == 4 and all(b.frame == mav.MAV_FRAME_GLOBAL_TERRAIN_ALT_INT and abs(b.z - 2.5) < 1e-4 for b in navs),
          'mission download: 4 waypoints, terrain frame, 2.5 m')
    bad = [(mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_NAV_WAYPOINT, 0, 0, *ll(5, 5), 30.0)]
    check(upload(m, bad, mav.MAV_MISSION_TYPE_MISSION) == mav.MAV_MISSION_UNSUPPORTED_FRAME, 'absolute-altitude frame refused')

    # ---- plan lanes onboard over the uploaded field (~1900 m^2: 10 L/ha fits the 2.5 L SITL tank)
    for name, val in ((b'TERR_ENABLE', 1.0), (b'SPRAY_RATE', 10.0)):
        m.mav.param_set_send(1, 1, name, val, mav.MAV_PARAM_TYPE_REAL32)
        recv(m, ['PARAM_VALUE'], 2.0, lambda x, n=name.decode(): x.param_id == n)
    r = command(m, mav.MAV_CMD_USER_1, 4.0, -1, 2.5, 4.0)
    check(r == mav.MAV_RESULT_ACCEPTED, 'onboard lane plan over the field (swath 4 m, 2.5 m above crop, 4 m/s)')
    plan = download(m, mav.MAV_MISSION_TYPE_MISSION)
    nav = [b for b in plan or [] if b.command == mav.MAV_CMD_NAV_WAYPOINT]
    spr = [b for b in plan or [] if b.command == mav.MAV_CMD_DO_SPRAYER]
    check(len(nav) >= 20 and len(spr) >= 2, 'planned mission downloaded: %d waypoints, %d sprayer items' % (len(nav), len(spr)))

    # ---- fly it
    check(command(m, mav.MAV_CMD_DO_SET_MODE, 1, MODE['AUTO']) == mav.MAV_RESULT_DENIED, 'Auto refused on the ground')
    check(command(m, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1) == mav.MAV_RESULT_ACCEPTED, 'armed')
    check(command(m, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5.0) == mav.MAV_RESULT_ACCEPTED, 'take off to 5 m')
    gp = recv(m, ['GLOBAL_POSITION_INT'], 30.0, lambda x: x.relative_alt > 4500)
    check(gp is not None, 'reached 5 m')
    check(command(m, mav.MAV_CMD_MISSION_START) == mav.MAV_RESULT_ACCEPTED, 'mission started (Auto)')
    t0 = time.time()
    peak_wp, n_total, agl = 0, len(nav), []
    end = time.time() + 300
    done = False
    while time.time() < end:
        msg = recv(m, ['MISSION_CURRENT', 'DISTANCE_SENSOR', 'STATUSTEXT'], 1.0)
        if msg is None:
            continue
        if msg.get_type() == 'MISSION_CURRENT':
            peak_wp = max(peak_wp, msg.seq)
        if msg.get_type() == 'DISTANCE_SENSOR':
            agl.append(msg.current_distance / 100.0)
        if any('Mission complete' in t for t in texts):
            done = True
            break
        if any('Failsafe' in t for t in texts):
            break
    check(done, 'mission complete (reached waypoint %d of %d) in %.0f s wall time' % (peak_wp + 1, n_total, time.time() - t0))
    cruise = [a for a in agl if a > 1.0]
    if cruise:
        mid = sorted(cruise)[len(cruise) // 2]
        check(abs(mid - 2.5) < 0.4, 'radar during the mission: median %.2f m above crop (target 2.5)' % mid)
    dis = recv(m, ['STATUSTEXT'], 120.0, lambda x: 'Disarmed' in x.text)
    check(dis is not None, 'RTL, landed and disarmed')
    print('ALL PASS')


if __name__ == '__main__':
    try:
        main()
    except Fail:
        sys.exit(1)
