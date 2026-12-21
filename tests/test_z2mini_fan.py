#!/usr/bin/env python3
"""The Z2-Mini supervisor runs the cooling fan (GPIO 75) as XFRobot's
application does: on from a 60.0 C SoC until it is back to 55.0 C. The
Z1-Mini build leaves GPIO 75 alone."""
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

# Only the Z2-Mini package sets the model the fan loop starts for.
for model in ('z1mini', 'z2mini'):
    script = for_model(service.encode(), model).decode()
    assert f'MODEL={model}\n' in script, model
    assert 'if [ "$MODEL" = z2mini ]; then\n    (while :; do fan_control; sleep 2; done)' in script, model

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
            (gpio / 'gpio75/value').write_text('1\n')
        log = root / 'log'
        log.write_text('')
        env = {'PATH': '/usr/bin:/bin', 'FAN_GPIO': str(gpio), 'SOC_TEMP': str(root / 'temp'), 'LOG': str(log)}
        result = subprocess.run(['sh', '-c', function + STEPS + script], env=env, capture_output=True, text=True)
        assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
        return result.stdout.split(), log.read_text(), gpio

    # Hysteresis: off until 60.0 C, on until 55.0 C; readings that are not
    # numbers change nothing. The first call sets the pin to an output, off.
    values, log, gpio = run('''
for t in 45000 59999 60000 58000 55001 55000 57000 59999 61000 x 61000; do step $t; done
''', exported=True)
    assert values == ['0', '0', '1', '1', '1', '0', '0', '0', '1', '1', '1'], values
    assert (gpio / 'gpio75/direction').read_text() == 'out\n'
    assert log.splitlines() == ['Cooling fan on: SoC 60 C', 'Cooling fan off: SoC 55 C',
                                'Cooling fan on: SoC 61 C'], log

    # Exported on first use when it is not yet; the fake export cannot create
    # the pin, so it is reported missing once and never tried again.
    _, log, gpio = run('''
echo 70000 >"$SOC_TEMP"; fan_control 2>>"$LOG"; fan_control 2>>"$LOG"; fan_control 2>>"$LOG"
''', exported=False)
    assert (gpio / 'export').read_text() == '75\n', (gpio / 'export').read_text()
    assert log.splitlines() == ['Cooling fan GPIO 75 unavailable; the fan stays off'], log

print('PASS Z2-Mini cooling fan: on at 60 C, off at 55 C, exported on first use; not on the Z1-Mini')
