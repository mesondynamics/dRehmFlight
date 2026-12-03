#!/usr/bin/env python3
"""Validate/import Cyclone RemoteMCU UI profiles through the local Agent only; never contact the gateway/MCU."""
import argparse
import json
from pathlib import Path
import re
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

PROFILE_DIR = Path(__file__).resolve().parents[2] / 'docs/remote-mcu'
TRIM_5DEG_PROFILE = ('cyclone-v15-xy-trim-5deg-flight.json', 'cyclone-v15-xy-trim-5deg-device.json')
S1_DIRECT_PROFILE = ('cyclone-v18-s1-direct-flight.json', 'cyclone-v18-s1-direct-device.json')
TRANSVERSE_LEAD_AB_PROFILE = ('cyclone-v21-transverse-lead-ab-flight.json',
                              'cyclone-v21-transverse-lead-ab-device.json')
OPENMV_HOVER_PROFILE = ('cyclone-v22-openmv-hover-flight.json',
                        'cyclone-v22-openmv-hover-device.json')
OPENMV_YAW_PROFILE = ('cyclone-v23-openmv-yaw-flight.json',
                      'cyclone-v23-openmv-yaw-device.json')
OPENMV_YAW_MONITOR_PROFILE = ('cyclone-v24-openmv-yaw-monitor-flight.json',
                              'cyclone-v24-openmv-yaw-monitor-device.json')
SG_VISION_LOCK_PROFILE = ('cyclone-v25-sg-vision-lock-flight.json',
                          'cyclone-v25-sg-vision-lock-device.json')
STICK_TARGET_PROFILE = ('cyclone-v26-stick-target-flight.json',
                        'cyclone-v26-stick-target-device.json')
PROFILE_FILES = {
    'v12': ('cyclone-rotor-flight.json', 'cyclone-rotor-device.json'),
    'v13': ('cyclone-v13-hover-slope-flight.json', 'cyclone-v13-hover-slope-device.json'),
    'v14': ('cyclone-v14-xy-trim-flight.json', 'cyclone-v14-xy-trim-device.json'),
    'v15': TRIM_5DEG_PROFILE,
    'v16': TRIM_5DEG_PROFILE,
    'v17': TRIM_5DEG_PROFILE,
    'v18': S1_DIRECT_PROFILE,
    'v19': S1_DIRECT_PROFILE,
    'v20': ('cyclone-v20-transverse-ab-flight.json', 'cyclone-v20-transverse-ab-device.json'),
    'v21': TRANSVERSE_LEAD_AB_PROFILE,
    'v22': OPENMV_HOVER_PROFILE,
    'v23': OPENMV_YAW_PROFILE,
    'v24': OPENMV_YAW_MONITOR_PROFILE,
    'v25': SG_VISION_LOCK_PROFILE,
    'v26': STICK_TARGET_PROFILE,
    'v27': STICK_TARGET_PROFILE,  # Derived below, with different waveform labels.
    'v28': STICK_TARGET_PROFILE,
    'v29': STICK_TARGET_PROFILE,
    'v30': STICK_TARGET_PROFILE,
    'v31': STICK_TARGET_PROFILE,
    'v32': STICK_TARGET_PROFILE,
    'v33': STICK_TARGET_PROFILE,
}
PARAMETER_IDS = set(range(1, 19)) | set(range(20, 29)) | set(range(30, 57)) | set(range(60, 118))
CURRENT_PARAMETER_IDS = PARAMETER_IDS | {118}
V21_PARAMETER_IDS = CURRENT_PARAMETER_IDS | {119}
V22_PARAMETER_IDS = V21_PARAMETER_IDS | set(range(120, 132))
V23_PARAMETER_IDS = V22_PARAMETER_IDS
V24_PARAMETER_IDS = V22_PARAMETER_IDS
V25_PARAMETER_IDS = V22_PARAMETER_IDS
V26_PARAMETER_IDS = V25_PARAMETER_IDS
V32_PARAMETER_IDS = V26_PARAMETER_IDS | {132}
V33_PARAMETER_IDS = V32_PARAMETER_IDS | {133}


def parameter_ids_for(version):
    return {
        **dict.fromkeys(('v26', 'v27', 'v28', 'v29', 'v30', 'v31'), V26_PARAMETER_IDS),
        'v33': V33_PARAMETER_IDS, 'v32': V32_PARAMETER_IDS, 'v25': V25_PARAMETER_IDS, 'v24': V24_PARAMETER_IDS,
        'v23': V23_PARAMETER_IDS, 'v22': V22_PARAMETER_IDS, 'v21': V21_PARAMETER_IDS,
        'v20': CURRENT_PARAMETER_IDS,
    }.get(version, PARAMETER_IDS)


def check(condition, message):
    if not condition:
        raise ValueError(message)


def label(value, maximum=128):
    return isinstance(value, str) and 0 < len(value.encode('utf-8')) <= maximum and \
        not any(ord(c) < 32 or 127 <= ord(c) <= 159 for c in value)


def validate(profiles, version='v12'):
    check(version in PROFILE_FILES, 'Unknown profile version')
    if version in ('v16', 'v17'):
        version = 'v15'  # These builds share the v15 telemetry layout and Web profile IDs.
    elif version == 'v19':
        version = 'v18'  # The S1 selector, mode and laser-event fields retain their wire meanings.
    app, device = profiles
    for p in profiles:
        check(set(p) == {'format_version', 'id', 'revision', 'name', 'data'}, 'Unknown profile fields')
        check(p['format_version'] == 1 and re.fullmatch(r'[A-Za-z0-9_-]{1,64}', p['id']), 'Profile identity')
        check(label(p['name']), 'Profile name exceeds Agent UTF-8 limit')
        check(len((json.dumps(p, ensure_ascii=False, indent=2) + '\n').encode()) <= 65536, 'Profile >64KiB')
    a, d = app['data'], device['data']
    check(a['kind'] == 'application' and a['schema_id'] == 1, 'Unsupported application schema')
    check(set(a) == {'kind', 'target_profile', 'schema_id', 'window_seconds', 'wave_layout',
                     'wave_windows', 'channels', 'cards', 'parameters', 'parameter_mode'}, 'Application fields')
    check(a['target_profile'] == 'teensy40-usb', 'Target profile mismatch')
    check(1 <= a['window_seconds'] <= 30 and a['wave_layout'] in ('stack', 'columns'), 'Wave layout')
    parameter_ids = parameter_ids_for(version)
    for key, ids in [('channels', set(range(32))), ('cards', set(range(1, 60))), ('parameters', parameter_ids)]:
        items = a[key]
        check(len(items) == len(ids) and {v['id'] for v in items} == ids, f'{key}: IDs/count mismatch')
        check(all(label(v['name']) for v in items), f'{key}: UTF-8 name limit')
    for c in a['channels']:
        check(set(c) == {'id', 'name', 'unit', 'precision', 'color', 'visible', 'scale'}, 'Channel fields')
        check(re.fullmatch(r'#[0-9a-fA-F]{6}', c['color']) and 0 <= c['precision'] <= 9, 'Channel format')
        check(1e-6 <= c['scale'] <= 1e6 and len(c['unit'].encode()) <= 24, 'Channel scale/unit')
    for c in a['cards']:
        check(set(c) <= {'id', 'name', 'unit', 'precision', 'warning_min', 'warning_max', 'enabled'}, 'Card fields')
        check(0 <= c['precision'] <= 9 and len(c['unit'].encode()) <= 24, 'Card format')
        if c.get('warning_min') is not None and c.get('warning_max') is not None:
            check(c['warning_min'] <= c['warning_max'], 'Card warning interval')
    for p in a['parameters']:
        check(set(p) <= {'id', 'name', 'enabled'}, 'Parameter label fields')
    windows = a['wave_windows']
    check(len(windows) == 8 and len({w['id'] for w in windows}) == 8, 'Wave windows limit/identity')
    for w in windows:
        check(set(w) == {'id', 'name', 'channels', 'height', 'window_seconds'}, 'Window fields')
        check(re.fullmatch(r'[A-Za-z0-9_-]{1,64}', w['id']) and label(w['name']), 'Window label')
        check(240 <= w['height'] <= 640 and 1 <= w['window_seconds'] <= 30, 'Window dimensions')
        check(len(w['channels']) <= 32 and len(set(w['channels'])) == len(w['channels']) and
              set(w['channels']) <= set(range(32)), 'Unknown/duplicate waveform channel')
    check(set(d) == {'kind', 'target_profile', 'application_profile', 'gateway_ip'}, 'Device fields')
    app_id_suffix, gateway = (('v7', '192.168.0.62') if version == 'v12' else
                              (version, '192.168.0.128' if version in ('v23', 'v24', 'v25', 'v26', 'v27', 'v28', 'v29', 'v30', 'v31', 'v32', 'v33') else '192.168.0.134'))
    check(app['id'] == f'drehmflight-cyclone-rotor-{app_id_suffix}' and
          device['id'] == f'drehmflight-cyclone-rotor-device-{app_id_suffix}', 'Profile version mismatch')
    check(d == {'kind': 'device', 'target_profile': a['target_profile'],
                'application_profile': app['id'], 'gateway_ip': gateway}, 'Device references')
    if version in ('v13', 'v14', 'v15', 'v18', 'v20', 'v21', 'v22', 'v23', 'v24', 'v25', 'v26'):
        channels = {c['id']: c for c in a['channels']}
        units = {3: '°', 11: 'g', 12: '码', 13: 'g', 14: 'g', 22: 'g'}
        if version in ('v14', 'v15', 'v18', 'v20', 'v21', 'v22', 'v23', 'v24', 'v25', 'v26'):
            units.update({26: ('µs / N·m', 3), 27: ('µs / N·m', 3)} if version in ('v21', 'v22', 'v23', 'v24', 'v25', 'v26') else {26: 'µs', 27: 'µs'})
            if version in ('v22', 'v23', 'v24', 'v25', 'v26'):
                units.update({28: 'm', 29: 'm', 30: 'm', 31: ('°', 2) if version in ('v24', 'v25', 'v26') else '' })
                # The four OpenMV channels are all recorded in the timing/vision window.
                for channel in (28, 29, 30, 31):
                    check(channels[channel]['visible'] and any(channel in w['channels'] for w in windows),
                          f'{version} OpenMV channel visibility/window mismatch')
            for card in a['cards']:
                if version not in ('v25', 'v26') and card['id'] in (43, 44):
                    check(card['unit'] == '°' and card['enabled'], 'Trim offset card unit/visibility')
        for channel, expected in units.items():
            unit = expected[0] if isinstance(expected, tuple) else expected
            precision_ok = not isinstance(expected, tuple) or channels[channel]['precision'] == expected[1]
            check(channels[channel]['unit'] == unit and precision_ok and
                  channels[channel]['scale'] == 1 and channels[channel]['visible'] and
                  any(channel in w['channels'] for w in windows),
                  f'{version} diagnostic channel {channel}: unit, precision, scaling or visibility mismatch')


V27_WAVE_LABELS = {
    11: ('普通 竖直比力 / 自旋 偏航力矩请求', 'g / N·m', 4),
    12: ('普通 DShot 均值 / 自旋 偏航力矩估计', '码 / N·m', 4),
    13: ('普通 AccX / 自旋 偏航积分', 'g / rad/s²', 4),
    14: ('普通 AccY / 自旋 分配标志 1残差或限幅 2偏航余量不足', 'g / 位', 3),
    28: ('普通 OpenMV X / 自旋 升力分配比例', 'm / 比例', 3),
    29: ('普通 OpenMV Y / 自旋 姿态总分配比例', 'm / 比例', 3),
    30: ('普通 OpenMV 高度 / 自旋 倾角误差', 'm / °', 3),
    31: ('普通 OpenMV imageYaw / 自旋 保护原因位', '° / 位', 2),
}


def load_profiles(version):
    profiles = [json.loads((PROFILE_DIR / name).read_text()) for name in PROFILE_FILES[version]]
    if version not in ('v27', 'v28', 'v29', 'v30', 'v31', 'v32', 'v33'):
        return profiles
    app, device = profiles
    app['id'] = f'drehmflight-cyclone-rotor-{version}'
    app['name'] = f'Cyclone Rotor {version} Spin Diagnostics'
    device['id'] = f'drehmflight-cyclone-rotor-device-{version}'
    device['name'] = f'Cyclone Rotor {version} Flight Gateway'
    device['data']['application_profile'] = app['id']
    for channel in app['data']['channels']:
        if channel['id'] in V27_WAVE_LABELS:
            channel['name'], channel['unit'], channel['precision'] = V27_WAVE_LABELS[channel['id']]
    windows = {window['id']: window for window in app['data']['wave_windows']}
    windows['heading'].update(name='航向、相位与飞行模式', channels=[6, 7, 3, 2])
    windows['attitude'].update(name='横滚俯仰角与机体横向角速度', channels=[15, 16, 20, 21])
    windows['actuators'].update(name='三路电机命令（DShot 码）', channels=[23, 24, 25])
    windows['inertial'].update(name='普通 比力与电机均值 / 自旋 偏航控制量', channels=[11, 12, 13, 14, 22])
    windows['timing'].update(name='普通 OpenMV 位姿 / 自旋 分配余量与保护', channels=[28, 29, 30, 31])
    if version in ('v28', 'v29', 'v30', 'v31', 'v32', 'v33'):
        cards = {item['id']: item for item in app['data']['cards']}
        cards[47]['name'] = '自旋保护位 1超速 4倾角 8分配 16超时'
        parameters = {item['id']: item for item in app['data']['parameters']}
        parameters[106]['name'] = '航向率误差记录阈值 / 停转瞬时包络 (°/s)'
        parameters[107].update(name='旧版转速跟踪保护时间（兼容保留）', enabled=False)
    if version in ('v32', 'v33'):
        app['data']['parameters'].append({'id': 132, 'name': '自旋横滚和俯仰阻尼倍率 (30 RPM)', 'enabled': True})
    if version == 'v33':
        app['data']['parameters'].append({'id': 133, 'name': '自旋横向陀螺力矩动态相位补偿混合比', 'enabled': True})
    return profiles


def exchange(agent, path, payload=None):
    check(path in ('/api/profiles', '/api/profiles/select'), 'Profile-only API')
    body = None if payload is None else json.dumps(payload, ensure_ascii=False, allow_nan=False).encode()
    request = Request(agent + path, data=body, headers={
        'Content-Type': 'application/json', 'x-remotemcu-intent': 'write'})
    with urlopen(request, timeout=5) as response:
        return json.load(response)


def same_content(a, b):
    return {k: v for k, v in a.items() if k != 'revision'} == \
        {k: v for k, v in b.items() if k != 'revision'}


def install(agent, profiles, select=False):
    address = urlsplit(agent)
    check(address.scheme == 'http' and address.hostname in ('127.0.0.1', 'localhost', '::1') and
          address.port is not None and not address.username and not address.password and
          address.path in ('', '/') and not address.query and not address.fragment, 'Loopback Agent URL required')
    agent = agent.rstrip('/')
    catalog = exchange(agent, '/api/profiles')
    original_selection = catalog['selection']
    for profile in profiles:  # Application first, then the device referencing it.
        old = next((p for p in catalog['profiles'] if p['id'] == profile['id']), None)
        if old is not None and same_content(old, profile):
            continue
        result = exchange(agent, '/api/profiles', {'profile': profile,
                          'expected_revision': old['revision'] if old else 0})
        check(same_content(result, profile), 'Agent profile readback differs')
    catalog = exchange(agent, '/api/profiles')
    for profile in profiles:
        found = next((p for p in catalog['profiles'] if p['id'] == profile['id']), None)
        check(found is not None and same_content(found, profile), 'Catalog readback differs')
    if select:
        selection = {'application': profiles[0]['id'], 'device': profiles[1]['id']}
        check(exchange(agent, '/api/profiles/select', selection) == selection, 'Selection readback differs')
    else:
        check(catalog['selection'] == original_selection, 'Selection changed concurrently; inspect Web')
    return {'installed': [p['id'] for p in profiles], 'selected': select, 'gateway_contacted': False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--agent', default='http://127.0.0.1:47301')
    parser.add_argument('--version', choices=tuple(PROFILE_FILES), default='v12',
                        help='Match the firmware layout (default: existing v12 profile)')
    parser.add_argument('--install', action='store_true', help='Import into local Agent; preserve current selection')
    parser.add_argument('--select', action='store_true', help='Also select new UI AFTER matching firmware is installed')
    args = parser.parse_args()
    try:
        check(not args.select or args.install, '--select requires --install')
        profiles = load_profiles(args.version)
        validate(profiles, args.version)
        result = install(args.agent, profiles, args.select) if args.install else {
            'validation': 'passed', 'channels': 32, 'states': 59,
            'parameters': len(parameter_ids_for(args.version)),
            'windows': 8, 'agent_contacted': False}
        print(json.dumps(result, ensure_ascii=False, indent=2))
    except (ValueError, KeyError, OSError, HTTPError, URLError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
