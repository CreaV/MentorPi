"""Unit tests for mentorpi_supervisor.system_health_node (pure Python, no ROS required)."""
from __future__ import annotations

import json
import subprocess
import sys
import unittest
from pathlib import Path
from unittest import mock

# Allow running directly via `python3 -m unittest` without colcon install.
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from mentorpi_supervisor.system_health_node import (  # noqa: E402
    PROC_MEMINFO_PATH,
    PROC_NET_WIRELESS_PATH,
    PROC_STAT_PATH,
    PROC_UPTIME_PATH,
    THERMAL_ZONE0_PATH,
    THROTTLED_FLAGS,
    SystemHealthCollector,
    compute_cpu_percent,
    parse_ip_addresses,
    parse_iw_link_rssi,
    parse_meminfo,
    parse_proc_net_wireless,
    parse_proc_stat_cpu,
    parse_thermal_zone_temp,
    parse_uptime,
    parse_vcgencmd_ext5v,
    parse_vcgencmd_temp,
    parse_vcgencmd_throttled,
)


EXPECTED_SCHEMA_KEYS = {
    'timestamp_s',
    'hostname',
    'uptime_s',
    'cpu_percent',
    'load_1m',
    'mem_used_mb',
    'mem_total_mb',
    'mem_percent',
    'soc_temp_c',
    'ext5v_v',
    'throttled_hex',
    'throttled_flags',
    'wifi_iface',
    'wifi_rssi_dbm',
    'ip_addresses',
    'errors',
}


SAMPLE_PROC_STAT_1 = """\
cpu  1000 100 400 8400 100 0 0 0 0 0
cpu0 250 25 100 2100 25 0 0 0 0 0
intr 12345 0 0
"""

SAMPLE_PROC_STAT_2 = """\
cpu  1200 100 500 9050 150 0 0 0 50 0
cpu0 300 25 125 2260 40 0 0 0 10 0
"""

SAMPLE_MEMINFO = """\
MemTotal:        8192000 kB
MemFree:         3072000 kB
MemAvailable:    6144000 kB
Buffers:          204800 kB
"""

SAMPLE_PROC_NET_WIRELESS = """\
Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE
 face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
 wlan0: 0000   58.  -52.  -256        0      0      0    123      0        0
"""

SAMPLE_IW_LINK = """\
Connected to aa:bb:cc:dd:ee:ff (on wlan0)
\tSSID: MentorPiLab
\tfreq: 5180.0
\tsignal: -61 dBm
\ttx bitrate: 390.0 MBit/s
"""

SAMPLE_IP_ADDR = """\
1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever preferred_lft forever
2: eth0    inet 192.168.1.50/24 metric 100 brd 192.168.1.255 scope global dynamic eth0\\       valid_lft 86000sec preferred_lft 86000sec
3: wlan0    inet 192.168.1.105/24 brd 192.168.1.255 scope global dynamic wlan0\\       valid_lft 43123sec preferred_lft 43123sec
3: wlan0    inet 192.168.1.205/24 scope global secondary wlan0\\       valid_lft 43123sec preferred_lft 43123sec
4: tailscale0    inet 100.64.1.2/32 scope global tailscale0\\       valid_lft forever preferred_lft forever
"""


class TestParsers(unittest.TestCase):
    def test_parse_uptime(self):
        self.assertEqual(parse_uptime('12345.678 45678.90\n'), 12345.68)
        with self.assertRaises(ValueError):
            parse_uptime('')
        with self.assertRaises(ValueError):
            parse_uptime('-1.0 0.0')

    def test_cpu_stat_and_delta(self):
        t1 = parse_proc_stat_cpu(SAMPLE_PROC_STAT_1)
        t2 = parse_proc_stat_cpu(SAMPLE_PROC_STAT_2)
        self.assertEqual(t1, (8500, 10000))
        # guest=50 must not be double-counted in total ticks.
        self.assertEqual(t2, (9200, 11000))
        self.assertIsNone(compute_cpu_percent(None, t1))
        self.assertEqual(compute_cpu_percent(t1, t2), 30.0)
        self.assertIsNone(compute_cpu_percent(t2, t2))
        self.assertIsNone(compute_cpu_percent(t2, t1))

    def test_parse_meminfo(self):
        used_mb, total_mb, mem_pct = parse_meminfo(SAMPLE_MEMINFO)
        self.assertEqual(used_mb, 2000)
        self.assertEqual(total_mb, 8000)
        self.assertEqual(mem_pct, 25.0)
        self.assertIsInstance(used_mb, int)
        self.assertIsInstance(total_mb, int)
        self.assertIsInstance(mem_pct, float)

        with self.assertRaises(ValueError):
            parse_meminfo('MemTotal: 8192000 kB\n')

    def test_parse_thermal_and_vcgencmd_temp(self):
        self.assertEqual(parse_thermal_zone_temp('48250\n'), 48.25)
        self.assertEqual(parse_vcgencmd_temp("temp=51.4'C\n"), 51.4)
        with self.assertRaises(ValueError):
            parse_thermal_zone_temp('not-a-number')
        with self.assertRaises(ValueError):
            parse_vcgencmd_temp('error=1')

    def test_parse_vcgencmd_ext5v(self):
        out = '   EXT5V_V volt(24)=5.12345000V\n'
        self.assertAlmostEqual(parse_vcgencmd_ext5v(out), 5.12345, places=6)
        with self.assertRaises(ValueError):
            parse_vcgencmd_ext5v('unexpected output')

    def test_parse_vcgencmd_throttled(self):
        hex_str, flags = parse_vcgencmd_throttled('throttled=0x0\n')
        self.assertEqual(hex_str, '0x0')
        self.assertEqual(flags, [])

        hex_str, flags = parse_vcgencmd_throttled('throttled=0x50005\n')
        self.assertEqual(hex_str, '0x50005')
        self.assertEqual(
            flags,
            [
                'undervoltage',
                'throttled',
                'undervoltage_occurred',
                'throttled_occurred',
            ],
        )

        # Verify every bit in THROTTLED_FLAGS decodes individually.
        for bit, name in THROTTLED_FLAGS.items():
            raw_hex = hex(1 << bit)
            got_hex, got_flags = parse_vcgencmd_throttled(f'throttled={raw_hex}\n')
            self.assertEqual(got_hex, raw_hex)
            self.assertEqual(got_flags, [name])

        with self.assertRaises(ValueError):
            parse_vcgencmd_throttled('throttled=invalid')

    def test_parse_wireless_rssi(self):
        self.assertEqual(parse_proc_net_wireless(SAMPLE_PROC_NET_WIRELESS, 'wlan0'), -52)
        self.assertIsNone(parse_proc_net_wireless(SAMPLE_PROC_NET_WIRELESS, 'wlan1'))
        unassoc = (
            'Inter-| sta-|\n'
            ' face | tus |\n'
            ' wlan0: 0000    0.  -256.  -256  0 0 0 0 0 0\n'
        )
        self.assertIsNone(parse_proc_net_wireless(unassoc, 'wlan0'))
        self.assertEqual(parse_iw_link_rssi(SAMPLE_IW_LINK), -61)
        self.assertIsNone(parse_iw_link_rssi('Not connected.\n'))

    def test_parse_ip_addresses(self):
        addrs = parse_ip_addresses(SAMPLE_IP_ADDR)
        self.assertEqual(
            addrs,
            {
                'eth0': '192.168.1.50',
                'wlan0': '192.168.1.105',
                'tailscale0': '100.64.1.2',
            },
        )
        self.assertNotIn('lo', addrs)


class TestSystemHealthCollector(unittest.TestCase):
    def _make_collector(self, files, commands, *, wifi_interface='wlan0', now=1735200000.126):
        state = {'now': now}

        def read_file(path: str) -> str:
            val = files[path]
            if isinstance(val, Exception):
                raise val
            if callable(val):
                return val()
            return val

        def run_cmd(cmd) -> str:
            key = tuple(cmd)
            if key not in commands:
                raise FileNotFoundError(f'unexpected command: {key}')
            val = commands[key]
            if isinstance(val, Exception):
                raise val
            if callable(val):
                return val()
            return val

        collector = SystemHealthCollector(
            wifi_interface=wifi_interface,
            read_file_fn=read_file,
            run_command_fn=run_cmd,
            time_fn=lambda: state['now'],
            hostname_fn=lambda: 'mentorpi-5',
            loadavg_fn=lambda: (0.426, 0.35, 0.28),
        )
        return collector, state

    def test_full_happy_path_and_cpu_delta_across_samples(self):
        stat_samples = iter([SAMPLE_PROC_STAT_1, SAMPLE_PROC_STAT_2])
        files = {
            PROC_UPTIME_PATH: '3600.55 12000.00\n',
            PROC_STAT_PATH: lambda: next(stat_samples),
            PROC_MEMINFO_PATH: SAMPLE_MEMINFO,
            THERMAL_ZONE0_PATH: '49500\n',
            PROC_NET_WIRELESS_PATH: SAMPLE_PROC_NET_WIRELESS,
        }
        commands = {
            ('vcgencmd', 'pmic_read_adc', 'EXT5V_V'): '   EXT5V_V volt(24)=5.08420000V\n',
            ('vcgencmd', 'get_throttled'): 'throttled=0x0\n',
            ('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'): SAMPLE_IP_ADDR,
        }

        collector, state = self._make_collector(files, commands)

        first = collector.sample()
        self.assertEqual(set(first.keys()), EXPECTED_SCHEMA_KEYS)
        self.assertEqual(first['timestamp_s'], 1735200000.13)
        self.assertEqual(first['hostname'], 'mentorpi-5')
        self.assertEqual(first['uptime_s'], 3600.55)
        self.assertIsNone(first['cpu_percent'])
        self.assertEqual(first['load_1m'], 0.43)
        self.assertEqual(first['mem_used_mb'], 2000)
        self.assertEqual(first['mem_total_mb'], 8000)
        self.assertEqual(first['mem_percent'], 25.0)
        self.assertEqual(first['soc_temp_c'], 49.5)
        self.assertAlmostEqual(first['ext5v_v'], 5.0842, places=6)
        self.assertEqual(first['throttled_hex'], '0x0')
        self.assertEqual(first['throttled_flags'], [])
        self.assertEqual(first['wifi_iface'], 'wlan0')
        self.assertEqual(first['wifi_rssi_dbm'], -52)
        self.assertEqual(
            first['ip_addresses'],
            {
                'eth0': '192.168.1.50',
                'wlan0': '192.168.1.105',
                'tailscale0': '100.64.1.2',
            },
        )
        self.assertEqual(first['errors'], [])

        state['now'] = 1735200001.126
        payload_str = collector.sample_json()
        second = json.loads(payload_str)
        self.assertEqual(set(second.keys()), EXPECTED_SCHEMA_KEYS)
        self.assertEqual(second['timestamp_s'], 1735200001.13)
        self.assertEqual(second['cpu_percent'], 30.0)
        self.assertEqual(second['errors'], [])

    def test_temp_and_wifi_fallbacks(self):
        files = {
            PROC_UPTIME_PATH: '100.0 200.0\n',
            PROC_STAT_PATH: SAMPLE_PROC_STAT_1,
            PROC_MEMINFO_PATH: SAMPLE_MEMINFO,
            THERMAL_ZONE0_PATH: FileNotFoundError('no thermal_zone0'),
            PROC_NET_WIRELESS_PATH: FileNotFoundError('no /proc/net/wireless'),
        }
        commands = {
            ('vcgencmd', 'measure_temp'): "temp=54.7'C\n",
            ('vcgencmd', 'pmic_read_adc', 'EXT5V_V'): 'EXT5V_V volt(24)=4.9500V\n',
            ('vcgencmd', 'get_throttled'): 'throttled=0x80008\n',
            ('iw', 'dev', 'wlan0', 'link'): SAMPLE_IW_LINK,
            ('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'): SAMPLE_IP_ADDR,
        }

        collector, _ = self._make_collector(files, commands)
        snap = collector.sample()
        self.assertEqual(snap['soc_temp_c'], 54.7)
        self.assertEqual(snap['wifi_rssi_dbm'], -61)
        self.assertEqual(snap['throttled_hex'], '0x80008')
        self.assertEqual(
            snap['throttled_flags'],
            ['soft_temperature_limit', 'soft_temperature_limit_occurred'],
        )
        self.assertEqual(snap['errors'], [])

    def test_wifi_disconnected_is_graceful_null_without_error(self):
        files = {
            PROC_UPTIME_PATH: '100.0 200.0\n',
            PROC_STAT_PATH: SAMPLE_PROC_STAT_1,
            PROC_MEMINFO_PATH: SAMPLE_MEMINFO,
            THERMAL_ZONE0_PATH: '45000\n',
            PROC_NET_WIRELESS_PATH: 'Inter-| sta-|\n face | tus |\n',
        }
        commands = {
            ('vcgencmd', 'pmic_read_adc', 'EXT5V_V'): 'EXT5V_V volt(24)=5.10V\n',
            ('vcgencmd', 'get_throttled'): 'throttled=0x0\n',
            ('iw', 'dev', 'wlan0', 'link'): 'Not connected.\n',
            ('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'): '',
        }

        collector, _ = self._make_collector(files, commands)
        snap = collector.sample()
        self.assertEqual(snap['wifi_iface'], 'wlan0')
        self.assertIsNone(snap['wifi_rssi_dbm'])
        self.assertEqual(snap['ip_addresses'], {})
        self.assertEqual(snap['errors'], [])

    def test_total_graceful_degradation_when_all_files_and_commands_fail(self):
        files = {
            PROC_UPTIME_PATH: FileNotFoundError('missing uptime'),
            PROC_STAT_PATH: PermissionError('no stat'),
            PROC_MEMINFO_PATH: OSError('meminfo io error'),
            THERMAL_ZONE0_PATH: FileNotFoundError('missing thermal'),
            PROC_NET_WIRELESS_PATH: FileNotFoundError('missing wireless'),
        }
        commands = {
            ('vcgencmd', 'measure_temp'): FileNotFoundError('vcgencmd not found'),
            ('vcgencmd', 'pmic_read_adc', 'EXT5V_V'): subprocess.TimeoutExpired(
                ['vcgencmd'], 1.5
            ),
            ('vcgencmd', 'get_throttled'): subprocess.CalledProcessError(
                1, ['vcgencmd'], output='VCHI initialization failed'
            ),
            ('iw', 'dev', 'wlan0', 'link'): FileNotFoundError('iw not found'),
            ('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'): subprocess.TimeoutExpired(
                ['ip'], 1.5
            ),
        }

        collector = SystemHealthCollector(
            wifi_interface='wlan0',
            read_file_fn=lambda p: (_ for _ in ()).throw(files[p]),
            run_command_fn=lambda c: (_ for _ in ()).throw(commands[tuple(c)]),
            time_fn=lambda: 1735200010.0,
            hostname_fn=lambda: 'macos-dev',
            loadavg_fn=lambda: (_ for _ in ()).throw(OSError('no loadavg')),
        )

        raw_json = collector.sample_json()
        snap = json.loads(raw_json)
        self.assertEqual(set(snap.keys()), EXPECTED_SCHEMA_KEYS)
        self.assertEqual(snap['timestamp_s'], 1735200010.0)
        self.assertEqual(snap['hostname'], 'macos-dev')
        self.assertIsNone(snap['uptime_s'])
        self.assertIsNone(snap['cpu_percent'])
        self.assertIsNone(snap['load_1m'])
        self.assertIsNone(snap['mem_used_mb'])
        self.assertIsNone(snap['mem_total_mb'])
        self.assertIsNone(snap['mem_percent'])
        self.assertIsNone(snap['soc_temp_c'])
        self.assertIsNone(snap['ext5v_v'])
        self.assertIsNone(snap['throttled_hex'])
        self.assertIsNone(snap['throttled_flags'])
        self.assertEqual(snap['wifi_iface'], 'wlan0')
        self.assertIsNone(snap['wifi_rssi_dbm'])
        self.assertEqual(snap['ip_addresses'], {})
        # Every failing metric reported a non-fatal error string.
        self.assertEqual(len(snap['errors']), 9)
        for prefix in (
            'uptime:',
            'cpu:',
            'load_1m:',
            'meminfo:',
            'soc_temp:',
            'ext5v_v:',
            'throttled:',
            'wifi_rssi:',
            'ip_addresses:',
        ):
            self.assertTrue(
                any(err.startswith(prefix) for err in snap['errors']),
                f'missing error prefix {prefix!r} in {snap["errors"]}',
            )

    def test_empty_wifi_interface_disables_wifi_probe(self):
        files = {
            PROC_UPTIME_PATH: '10.0 20.0\n',
            PROC_STAT_PATH: SAMPLE_PROC_STAT_1,
            PROC_MEMINFO_PATH: SAMPLE_MEMINFO,
            THERMAL_ZONE0_PATH: '40000\n',
        }
        commands = {
            ('vcgencmd', 'pmic_read_adc', 'EXT5V_V'): 'EXT5V_V volt(24)=5.05V\n',
            ('vcgencmd', 'get_throttled'): 'throttled=0x0\n',
            ('ip', '-4', '-o', 'addr', 'show', 'scope', 'global'): SAMPLE_IP_ADDR,
        }
        collector, _ = self._make_collector(files, commands, wifi_interface='')
        snap = collector.sample()
        self.assertIsNone(snap['wifi_iface'])
        self.assertIsNone(snap['wifi_rssi_dbm'])
        self.assertEqual(snap['errors'], [])

    def test_default_command_runner_enforces_short_timeout(self):
        collector = SystemHealthCollector(command_timeout_s=10.0)
        with mock.patch('subprocess.check_output', return_value='throttled=0x0\n') as mocked:
            out = collector._run_command(('vcgencmd', 'get_throttled'))
        self.assertEqual(out, 'throttled=0x0\n')
        mocked.assert_called_once()
        _, kwargs = mocked.call_args
        self.assertLessEqual(kwargs['timeout'], 2.0)
        self.assertGreater(kwargs['timeout'], 0.0)

    def test_live_host_smoke_never_raises_and_produces_valid_json(self):
        collector = SystemHealthCollector(command_timeout_s=0.5)
        raw = collector.sample_json()
        parsed = json.loads(raw)
        self.assertEqual(set(parsed.keys()), EXPECTED_SCHEMA_KEYS)
        self.assertIsInstance(parsed['timestamp_s'], float)
        self.assertIsInstance(parsed['hostname'], str)
        self.assertIsInstance(parsed['ip_addresses'], dict)
        self.assertIsInstance(parsed['errors'], list)


if __name__ == '__main__':
    unittest.main()
