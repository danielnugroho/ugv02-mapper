"""Local mission documents. No dependency on Qt, ROS or the rover transport."""
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
from math import isfinite
import re

POLICIES = ('supervised', 'independent')
FAILURES = ('pause', 'abort', 'skip')
RECOVERY = ('pause', 'auto')
DIRECTIVE = re.compile(r'^#\s*UGV02\s+(radio_loss|on_failure|obstacle_recovery)\b', re.I)
MAX_BYTES = 256 * 1024
MAX_STEPS = 512
MAX_VISITS = 2048

# Standalone console archives don't have access to the ROS package directory.
EXAMPLES = {
    'Square · 1 m': 'D:1.0\nT:-90\n' * 4,
    'Triangle · 1.5 m': 'D:1.5\nT:-120\n' * 3,
    'Out and back · 2 m': 'D:2.0\nP:1.0\nT:-180\nP:1.0\nD:2.0\nT:-180\n',
    'Nav2 · six goals': 'G:1,0\nG:1.5,1\nG:0.5,2\nG:0,4\nG:-0.5,1.5\nG:0,0\n',
}
COMMANDS = {
    'D': ('Drive', 'Metres · positive forward, negative reverse', '1.0'),
    'T': ('Arc turn', 'Degrees · positive right, negative left (±180°)', '-90'),
    'S': ('Set speed', 'm/s for subsequent drives · above 0 up to 1', '0.30'),
    'P': ('Pause', 'Seconds at rest', '1'),
    'W': ('Wait for operator', 'Timeout in seconds · 0 waits indefinitely', '0'),
    'G': ('Nav2 goal', 'X, Y in metres · optional yaw in degrees (+ right)', '1, 0'),
    'R': ('Repeat', 'Additional passes · 0 loops forever', '1'),
}


@dataclass(frozen=True)
class Step:
    line: int
    op: str
    args: tuple

    @property
    def label(self):
        v = self.args[0]
        if self.op == 'D':
            return 'Forward' if v >= 0 else 'Reverse'
        if self.op == 'T':
            return 'Arc right' if v >= 0 else 'Arc left'
        return COMMANDS[self.op][0]

    @property
    def detail(self):
        v = self.args[0]
        if self.op == 'G':
            return f'{v:g}, {self.args[1]:g} m' + (f'  ·  {self.args[2]:g}°' if len(self.args) == 3 else '')
        if self.op == 'R':
            return f'{v:g} more' if v else 'Forever'
        if self.op == 'W' and v == 0:
            return 'Until continued'
        return f'{abs(v):g}' + {'D': ' m', 'P': ' s', 'W': ' s max', 'T': '°', 'S': ' m/s'}[self.op]


def unpack(text, *, with_failure=False, with_recovery=False):
    """Missing settings use supervised control and pause for intervention."""
    if len(text.encode('utf-8')) > MAX_BYTES or '\0' in text:
        raise ValueError('Expected a UTF-8 mission of at most 256 KiB.')
    settings = {}
    lines = []
    for number, line in enumerate(text.lstrip('\ufeff').splitlines(), 1):
        match = DIRECTIVE.match(line.strip())
        if match:
            key = match.group(1).lower()
            options = dict(radio_loss=POLICIES, on_failure=FAILURES, obstacle_recovery=RECOVERY)[key]
            value = line.strip()[match.end():].strip().lower()
            if key in settings or not value.startswith('=') or value[1:].strip() not in options:
                raise ValueError(f'Line {number} has a duplicate or invalid {key} setting.')
            settings[key] = value[1:].strip()
        else:
            lines.append(line)
    body = ('\n'.join(lines), settings.get('radio_loss', 'supervised'))
    recovery = settings.get('obstacle_recovery', 'pause')
    if recovery == 'auto':
        check_recovery(parse(body[0])[0], body[1], recovery)
    if with_recovery:
        return (*body, settings.get('on_failure', 'pause'), recovery)
    return (*body, settings.get('on_failure', 'pause')) if with_failure else body


def parse_step(text, line=1):
    code = text.partition('#')[0].strip()
    op, sep, value = code.partition(':')
    op, value = op.strip().upper(), value.strip()
    if not sep or op not in COMMANDS:
        raise ValueError('Expected D, T, S, P, W, G or R followed by a colon and value.')
    fields = value.replace(',', ' ').split() if op == 'G' else [value]
    if op == 'G' and (len(fields) not in (2, 3) or any(not s.strip() for s in value.split(','))):
        raise ValueError('Use G:x,y or G:x,y,yaw with no missing values.')
    try:
        args = tuple(map(float, fields))
    except ValueError:
        raise ValueError(f'{op} needs numeric values.') from None
    if not all(isfinite(v) and abs(v) <= 1_000_000 for v in args):
        raise ValueError('Use finite numbers of magnitude at most 1,000,000.')
    v = args[0]
    if op == 'S' and not 0 < v <= 1.0:
        raise ValueError('Speed must be above 0 and at most 1 m/s.')
    if op == 'T' and abs(v) > 180:
        raise ValueError('Split turns larger than 180° into separate steps.')
    if op in ('P', 'W') and v < 0:
        raise ValueError('Duration cannot be negative.')
    if op == 'R':
        try:
            if v < 0 or not v.is_integer() or Decimal(value) != int(v):
                raise ValueError('Repeat needs a whole number of extra passes, or 0 for forever.')
        except InvalidOperation:
            raise ValueError('Invalid repeat count.') from None
    if op == 'S' and v < 1e-6:
        raise ValueError('Speed is too small for the offline time estimate.')
    return Step(line, op, args)


def parse(text):
    """Return steps and line-numbered errors. Never simulate a partial parse."""
    steps, errors = [], []
    if '\0' in text:
        return [], [(1, 'Remove null characters from the script.')]
    if len(text.encode('utf-8')) > MAX_BYTES - 64:
        return [], [(1, 'Shorten the script to fit a 256 KiB mission file.')]
    for n, raw in enumerate(text.split('\n'), 1):
        if DIRECTIVE.match('#' + raw.partition('#')[2].strip()):
            errors.append((n, 'Choose mission policies from the menus instead.'))
        elif raw.partition('#')[0].strip():
            try:
                steps.append(parse_step(raw, n))
            except ValueError as exc:
                errors.append((n, str(exc)))
            if len(steps) > MAX_STEPS:
                errors.append((n, f'Limit plans to {MAX_STEPS} steps.'))
                break
    for s in steps[:-1]:
        if s.op == 'R':
            errors.append((s.line, 'Repeat can only appear once, at the end.'))
    if not steps and not errors:
        errors.append((1, 'Add a step or open an example to begin.'))
    if steps and steps[-1].op == 'R':
        r = steps[-1]
        if len(steps) == 1:
            errors.append((r.line, 'Add a step before Repeat.'))
        elif (len(steps) - 1) * (1 + r.args[0]) > MAX_VISITS:
            errors.append((r.line, f'Limit the preview to {MAX_VISITS} total steps.'))
    return steps, errors


def check_recovery(steps, policy, recovery):
    if recovery not in RECOVERY:
        raise ValueError('Unknown obstacle recovery policy.')
    if recovery == 'auto' and (policy != 'supervised' or not any(s.op == 'G' for s in steps)):
        raise ValueError('Automatic recovery requires a supervised mission with a Nav2 goal.')


def pack(text, policy, failure='pause', recovery='pause'):
    """The rover skips whole-line comments, but won't parse trailing comments."""
    steps, errors = parse(text)
    if errors or policy not in POLICIES:
        raise ValueError(errors[0][1] if errors else 'Unknown radio policy.')
    if failure not in FAILURES:
        raise ValueError('Unknown failure policy.')
    lines = [f'# UGV02 radio_loss={policy}', f'# UGV02 on_failure={failure}']
    check_recovery(steps, policy, recovery)
    if recovery == 'auto':
        lines.append('# UGV02 obstacle_recovery=auto')
    for raw in text.split('\n'):
        code, sep, note = raw.partition('#')
        if sep and code.strip():
            lines.append('#' + note)
            raw = code.rstrip()
        lines.append(raw)
    result = '\n'.join(lines).rstrip('\n') + '\n'
    if len(result.encode('utf-8')) > MAX_BYTES:
        raise ValueError('Shorten the script to fit a 256 KiB mission file.')
    return result
