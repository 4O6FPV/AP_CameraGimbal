#!/usr/bin/env python3
"""The Z2-Mini supervisor runs the fan output (GPIO 75), for a fan connected
there, from start-up and turns it off only while the SoC is below 10.0 C, on
again from 15.0 C. The Z1-Mini build leaves GPIO 75 alone."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from build_z1mini_package import for_model  # noqa: E402

service = (ROOT / 'packaging/z1mini/service.sh').read_text()
match = re.search(r'^FAN_GPIO=.*?^fan_control\(\)\n\{\n.*?^\}\n', service, re.S | re.M)
assert match, 'fan_control is missing from service.sh'
function = match.group(0)

# Only the Z2-Mini package sets the model the fan starts for: once before the
# card, the ISP and the web server, then in its loop.
for model in ('z1mini', 'z2mini'):
    script = for_model(service.encode(), model).decode()
    assert f'MODEL={model}\n' in script, model
    first = script.index('[ "$MODEL" != z2mini ] || fan_control\n')
    loop = script.index('if [ "$MODEL" = z2mini ]; then\n    (while :; do fan_control; sleep 2; done)')
    assert script.index('controller_running; then') < first < script.index('\nmount_whole_card\n') < loop, model

STEPS = r'''
step() { echo "$1" >"$SOC_TEMP"; fan_control 2>>"$LOG"; cat "$FAN_GPIO/gpio75/value"; }
'''

with tempfile.TemporaryDirectory(prefix='z2mini-fan-') as directory:
    root = Path(directory)

    def run(script, exported):
        gpio = root / 'gpio'
        if gpio.exists():
            subprocess.run(['rm', '-rf', str(gpio)], check=True)
        gpio.mkdir()
        (gpio / 'export').write_text('')
        if exported:
            (gpio / 'gpio75').mkdir()
            (gpio / 'gpio75/direction').write_text('in\n')
            (gpio / 'gpio75/value').write_text('0\n')
        log = root / 'log'
        log.write_text('')
        env = {'PATH': '/usr/bin:/bin', 'FAN_GPIO': str(gpio), 'SOC_TEMP': str(root / 'temp'), 'LOG': str(log)}
        result = subprocess.run(['sh', '-c', function + STEPS + script], env=env, capture_output=True, text=True)
        assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
        return result.stdout.split(), log.read_text(), gpio

    # The first call sets the pin to an output, on, whatever the temperature.
    # Then: off below 10.0 C, on again from 15.0 C; readings that are not
    # numbers change nothing, and a SoC below 0 C counts as cold.
    values, log, gpio = run('''
for t in 45000 80000 10000 9999 12000 14999 15000 x 9000 -3000 x 14000 15500 70000; do step $t; done
''', exported=True)
    assert values == ['1', '1', '1', '0', '0', '0', '1', '1', '0', '0', '0', '0', '1', '1'], values
    assert (gpio / 'gpio75/direction').read_text() == 'out\n'
    assert log.splitlines() == ['Fan output GPIO 75 on at start-up', 'Fan output GPIO 75 off: SoC 9 C',
                                'Fan output GPIO 75 on: SoC 15 C', 'Fan output GPIO 75 off: SoC 9 C',
                                'Fan output GPIO 75 on: SoC 15 C'], log

    # Cold at start-up: on first, then off at the first reading.
    values, log, _ = run('for t in -12000 -2000 16000; do step $t; done', exported=True)
    assert values == ['0', '0', '1'], values
    assert log.splitlines() == ['Fan output GPIO 75 on at start-up', 'Fan output GPIO 75 off: SoC -12 C',
                                'Fan output GPIO 75 on: SoC 16 C'], log

    # No temperature to read: the fan stays on.
    values, log, _ = run('fan_control 2>>"$LOG"; fan_control 2>>"$LOG"; cat "$FAN_GPIO/gpio75/value"',
                         exported=True)
    assert values == ['1'] and log.splitlines() == ['Fan output GPIO 75 on at start-up'], (values, log)

    # Exported on first use when it is not yet; the fake export cannot create
    # the pin, so it is reported missing once and never tried again.
    _, log, gpio = run('''
echo 70000 >"$SOC_TEMP"; fan_control 2>>"$LOG"; fan_control 2>>"$LOG"; fan_control 2>>"$LOG"
''', exported=False)
    assert (gpio / 'export').read_text() == '75\n', (gpio / 'export').read_text()
    assert log.splitlines() == ['Fan output GPIO 75 unavailable'], log

print('PASS Z2-Mini fan output: on from start-up, off below 10 C, on again at 15 C, '
      'exported on first use; not on the Z1-Mini')
