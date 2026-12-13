#!/usr/bin/env python3
# Bench test for the fast drive ramp, command files and startup file (firmware 1.13 and later).
#
# Runs on a bare ItsyBitsy M4 or an RF generator board, over USB serial. Needs a test build, which
# adds the GFROUT command (ramp state, update number, PWM counts and micros() timestamps):
#
#   PLATFORMIO_BUILD_FLAGS="-DDRAMP_TEST" pio run -t upload
#   git checkout firmware/          # the build overwrites the release files in firmware/
#
# Bare ItsyBitsy M4 wiring: MOSI (PWRON, pin 25) to 3V, 4.7k pull-ups on SDA and SCL, and a FAT
# file system on the QSPI flash. Uploading overwrites the settings saved in internal flash.
#
# The test turns RF on (SENA,TRUE) and drives the PWM output: do not run it with an RF head
# connected. It checks every sampled ramp level against a model of the firmware's plan, the delay
# and duration from the board's own timestamps, and the files. It resets the board twice, and ends
# with an empty startup.txt (ramp.txt keeps the saved test ramp) and RF off.
#
# Usage: python3 tests/hwtest.py [port]      (default: the first Adafruit USB serial port)
# Needs pyserial; PlatformIO's Python has it (~/.platformio/penv/bin/python).
import sys, time, serial
import serial.tools.list_ports

PWM = 2400
results = []

PORT = sys.argv[1] if len(sys.argv) > 1 else None

def find_port():
    if PORT: return PORT
    ports = [p.device for p in serial.tools.list_ports.comports() if p.vid == 0x239A]   # Adafruit
    return ports[0] if ports else None

class Dev:
    def __init__(self):
        self.open()
    def open(self, wait=0):
        t0 = time.time()
        while True:
            p = find_port()
            if p:
                try:
                    self.s = serial.Serial(p, 115200, timeout=0.05)
                    break
                except Exception:
                    pass
            if time.time() - t0 > wait: raise RuntimeError('no port')
            time.sleep(0.2)
        time.sleep(0.3)
        self.s.reset_input_buffer()
    def close(self):
        self.s.close()
    def cmd(self, c, until=None, timeout=3.0):
        self.s.reset_input_buffer()
        self.s.write((c + '\n').encode())
        buf = b''
        t0 = time.time()
        while time.time() - t0 < timeout:
            buf += self.s.read(self.s.in_waiting or 1)
            if buf.startswith(b'\x15') and buf.endswith(b'\n\r'): return ('NAK', None)
            i = buf.find(b'\x06')
            if i >= 0:
                rest = buf[i + 1:]
                if until is not None:
                    if rest.endswith(until): return ('ACK', rest.decode(errors='replace'))
                    continue
                if rest == b'\n\r': return ('ACK', None)
                if rest.endswith(b'\r\n'): return ('ACK', rest.decode(errors='replace').strip())
        return ('TIMEOUT', buf)
    def get(self, c):
        r, v = self.cmd(c)
        if r != 'ACK': raise RuntimeError('%s -> %s %r' % (c, r, v))
        return v
    def ok(self, c):
        r, v = self.cmd(c)
        if r != 'ACK': raise RuntimeError('%s -> %s %r' % (c, r, v))
    def out(self):
        f = self.get('GFROUT').split(',')
        return [int(x) for x in f]

def check(name, cond, info=''):
    results.append((name, bool(cond), info))
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else '  ' + str(info)))
    sys.stdout.flush()

def expect_nak(d, c, name, err=None):
    r, _ = d.cmd(c)
    e = d.get('GERR') if r == 'NAK' else None
    good = (r == 'NAK') and (err is None or e == str(err))
    check(name, good, '%s err=%s' % (r, e))

# Model of the firmware's plan

def dc(pct):
    pct = max(0.0, min(100.0, pct))
    return int(PWM * pct / 100.0 + 0.5)

def cdiv(a, b):
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q

class Plan:
    def __init__(self, s, e, ms, rate, table=None, maxd=100.0, standby=None):
        t, r = [], []
        tn = len(table) if table else 0
        if tn == 0 or table[0][0] > 0: t.append(0.0); r.append(0.0)
        for (a, b) in (table or []): t.append(a); r.append(b)
        if tn == 0 or table[-1][0] < 1: t.append(1.0); r.append(100.0)
        self.steps = max(1, int(ms * rate / 1000.0 + 0.5))
        s = max(0.0, min(maxd, s)); e = max(0.0, min(maxd, e))
        self.step = [int(x * self.steps + 0.5) for x in t]
        self.step[0] = 0; self.step[-1] = self.steps
        self.level = [dc(s + x * (e - s) / 100.0) for x in r]
        self.n = len(t)
        self.standby = None if standby is None else dc(min(standby, maxd))
        self.rate = rate
    def at(self, i):
        j = 0
        while j < self.n - 2 and i >= self.step[j + 1]: j += 1
        ln = self.step[j + 1] - self.step[j]
        if ln <= 0: return self.level[j + 1]
        x = (self.level[j + 1] - self.level[j]) * (i - self.step[j])
        return self.level[j] + cdiv(x + ln // 2 if x >= 0 else x - ln // 2, ln)
    def final(self):
        return self.level[-1] if self.standby is None else self.standby

def run_ramp(d, plan, name, delay_ms=0.0, timeout=15.0):
    """Trigger with TFR, sample GFROUT until idle, check every sample, the final level and timing."""
    d.ok('TFR')
    samples = []
    t0 = time.time()
    while time.time() - t0 < timeout:
        o = d.out()
        samples.append(o)
        if o[0] == 0: break
    run = [o for o in samples if o[0] == 2]
    bad = [(o[1], o[2], plan.at(o[1])) for o in run if abs(o[2] - plan.at(o[1])) > 1]
    last = samples[-1]
    check(name + ': levels match plan (%d samples)' % len(run), len(run) > 0 and not bad, bad[:5])
    check(name + ': final level', last[0] == 0 and abs(last[2] - plan.final()) <= 1, (last[2], plan.final()))
    dly = last[4] - last[3]
    dur = last[5] - last[4]
    exp_dur = plan.steps * 1e6 / plan.rate
    check(name + ': delay %.1f uS (expect %.1f)' % (dly, delay_ms * 1000), abs(dly - delay_ms * 1000) <= 20 + delay_ms * 1000 * 0.001, dly)
    check(name + ': duration %.1f uS (expect %.1f)' % (dur, exp_dur), abs(dur - exp_dur) <= 20 + exp_dur * 0.001, dur)
    return samples

def setup_ramp(d, s, e, ms, rate, shape='LINEAR', table=None, delay=0, standby='HOLD'):
    d.ok('SFRSD,%g' % s); d.ok('SFRED,%g' % e); d.ok('SFRTM,%g' % ms); d.ok('SFRRATE,%d' % rate)
    d.ok('SFRSHP,' + shape); d.ok('SFRDLY,%g' % delay); d.ok('SFRSTBY,' + str(standby))
    if table is not None:
        d.ok('SFRTBL' + ''.join(',%g,%g' % (a, b) for a, b in table))

def main():
    d = Dev()
    v = d.get('GVER')
    check('GVER is 1.13', '1.13' in v, v)
    d.ok('SMPWR,10000'); d.ok('SMDRV,100'); d.ok('SENA,TRUE')
    time.sleep(0.3)

    # --- Command validation
    expect_nak(d, 'SFRSHP,BAD', 'SFRSHP bad value NAKs', 2)
    d.ok('SFRSHP,TABLE'); check('GFRSHP TABLE', d.get('GFRSHP') == 'TABLE')
    tbl32 = [(round(k / 31.0, 4), round(100.0 * ((k * 37) % 101) / 100.0, 2)) for k in range(32)]
    line = 'SFRTBL' + ''.join(',%.4f,%.2f' % p for p in tbl32)
    r, _ = d.cmd(line)
    check('SFRTBL 32 points ACK (line %d chars)' % len(line), r == 'ACK', r)
    g = d.get('GFRTBL')
    check('GFRTBL round trip of 32 points', g == line[len('SFRTBL,'):], g[:80])
    expect_nak(d, line + ',1,50', 'SFRTBL 33 points NAKs', 2)
    check('table unchanged after NAK', d.get('GFRTBL') == g)
    expect_nak(d, 'SFRTBL,0.5,10,0.4,20', 'SFRTBL times going back NAK', 2)
    expect_nak(d, 'SFRTBL,0.5,101', 'SFRTBL level > 100 NAKs', 2)
    expect_nak(d, 'SFRTBL,1.5,50', 'SFRTBL time > 1 NAKs', 2)
    expect_nak(d, 'SFRTBL,0.5,abc', 'SFRTBL non number NAKs', 2)
    expect_nak(d, 'SFRTBL,0.5', 'SFRTBL odd count NAKs', 2)
    d.ok('SFRTBL'); check('SFRTBL with no points clears', d.get('GFRTBL') == '')
    d.ok('SFRTBL,0.5,50,0.5,80'); check('equal times accepted', d.get('GFRTBL') == '0.5000,50.00,0.5000,80.00')
    expect_nak(d, 'SFRDLY,-1', 'SFRDLY -1 NAKs', 2)
    expect_nak(d, 'SFRDLY,10001', 'SFRDLY 10001 NAKs', 2)
    d.ok('SFRDLY,2.5'); check('GFRDLY 2.500', d.get('GFRDLY') == '2.500', d.get('GFRDLY'))
    d.ok('SFRSTBY,HOLD'); check('GFRSTBY HOLD', d.get('GFRSTBY') == 'HOLD')
    d.ok('SFRSTBY,5'); check('GFRSTBY 5', d.get('GFRSTBY') == '5.00', d.get('GFRSTBY'))
    expect_nak(d, 'SFRSTBY,101', 'SFRSTBY 101 NAKs', 2)
    d.ok('SFRENA,FALSE')
    expect_nak(d, 'TFR', 'TFR with ramp mode off NAKs', 2)

    # --- Idle output
    setup_ramp(d, 10, 40, 1000, 1000, standby=5)
    d.ok('SFRENA,TRUE'); time.sleep(0.05)
    check('enable outputs standby', d.out()[2] == dc(5), d.out())
    d.ok('SFRSTBY,7'); check('standby change while idle is output', d.out()[2] == dc(7), d.out())
    d.ok('SFRENA,FALSE'); d.ok('SFRSTBY,HOLD'); d.ok('SFRENA,TRUE')
    check('enable with HOLD outputs first level', d.out()[2] == dc(10), d.out())

    # --- Ramps
    setup_ramp(d, 0, 40, 1000, 1000)
    run_ramp(d, Plan(0, 40, 1000, 1000), 'linear 0-40 % 1 s')
    setup_ramp(d, 50, 10, 500, 2000, standby=3)
    run_ramp(d, Plan(50, 10, 500, 2000, standby=3), 'linear down 50-10 %, standby 3 %')
    tb = [(0.1, 80), (0.4, 80), (0.4, 20), (0.7, 100)]
    setup_ramp(d, 0, 40, 1000, 1000, 'TABLE', tb, standby=0)
    run_ramp(d, Plan(0, 40, 1000, 1000, tb, standby=0), 'table rise/flat/step, 0 and 1 added')
    tb2 = [(0, 100), (0, 0), (0.5, 50), (1, 60)]
    setup_ramp(d, 10, 50, 800, 1000, 'TABLE', tb2)
    run_ramp(d, Plan(10, 50, 800, 1000, tb2), 'table with step at 0 and point at 1')
    setup_ramp(d, 0, 40, 1000, 1000, 'TABLE', tbl32)
    run_ramp(d, Plan(0, 40, 1000, 1000, tbl32), 'table 32 points')
    d.ok('SFRTBL')
    run_ramp(d, Plan(0, 40, 1000, 1000), 'empty table = linear')
    setup_ramp(d, 0, 40, 10, 20000)
    run_ramp(d, Plan(0, 40, 10, 20000), '20 kHz 10 mS')
    for dl in (0.005, 5, 19.99, 20.005, 50, 1500):
        setup_ramp(d, 0, 20, 100, 5000, delay=dl)
        run_ramp(d, Plan(0, 20, 100, 5000), 'delay %g mS' % dl, delay_ms=max(dl, 0.010))

    # --- Retrigger during the delay
    setup_ramp(d, 0, 20, 100, 5000, delay=300)
    d.ok('TFR'); time.sleep(0.02); first = d.out()
    time.sleep(0.1); d.ok('TFR')
    while d.out()[0] != 0: time.sleep(0.02)
    o = d.out()
    check('retrigger during delay restarts it', o[3] - first[3] > 90000 and abs((o[4] - o[3]) - 300000) < 50, (o[3] - first[3], o[4] - o[3]))

    # --- Plan change during a ramp is used from the next trigger
    setup_ramp(d, 0, 40, 2000, 1000)
    d.ok('TFR'); time.sleep(0.5); d.ok('SFRED,10')
    while d.out()[0] != 0: time.sleep(0.02)
    check('change during ramp: ramp kept old end', d.out()[2] == dc(40), d.out())
    run_ramp(d, Plan(0, 10, 2000, 1000), 'next ramp uses new end')

    # --- Retrigger with no settings change between ramps (no plan rebuild, ramp mode not cycled)
    for sb in ('HOLD', 3):
        setup_ramp(d, 0, 30, 200, 5000, standby=sb)
        p = Plan(0, 30, 200, 5000, standby=None if sb == 'HOLD' else sb)
        trig = []
        for k in range(3):
            smp = run_ramp(d, p, 'repeat TFR %d, standby %s' % (k + 1, sb))
            trig.append(smp[-1][3])
        check('repeat TFR, standby %s: each TFR started a new ramp' % sb,
              all(b - a > 100000 for a, b in zip(trig, trig[1:])), trig)

    # --- Retrigger during a running ramp restarts it from the first level
    setup_ramp(d, 0, 30, 1000, 1000)
    d.ok('TFR'); time.sleep(0.4); first = d.out()
    d.ok('TFR'); time.sleep(0.02); o = d.out()
    check('retrigger during ramp goes back to the start', o[0] == 2 and o[1] < first[1] and o[2] < first[2], (first, o))
    while d.out()[0] != 0: time.sleep(0.02)
    o = d.out()
    check('retrigger during ramp: full duration from the new start',
          o[4] - first[4] > 300000 and abs((o[5] - o[4]) - 1000000) < 50 and o[2] == dc(30), (first, o))

    # --- SMDRV
    setup_ramp(d, 0, 40, 500, 1000)
    d.ok('SMDRV,20'); time.sleep(0.2)
    run_ramp(d, Plan(0, 40, 500, 1000, maxd=20), 'SMDRV 20 limits the ramp')
    d.ok('SMDRV,100'); time.sleep(0.2)

    # --- Over power during the ramp and during the delay
    for dl in (0, 500):
        setup_ramp(d, 30, 40, 2000, 1000, delay=dl, standby=10)
        d.ok('TFR'); time.sleep(0.3); d.ok('SMPWR,-1000'); time.sleep(0.2)
        o = d.out(); d.ok('SMPWR,10000')
        check('over power (delay %d) stops and outputs lowest' % dl, o[0] == 0 and o[2] == dc(10), o)

    # --- RF off during a ramp
    setup_ramp(d, 0, 40, 2000, 1000, standby=4)
    d.ok('TFR'); time.sleep(0.3); d.ok('SENA,FALSE'); time.sleep(0.3)
    o = d.out()
    check('RF off stops the ramp, standby held', o[0] == 0 and o[2] == dc(4), o)
    expect_nak(d, 'TFR', 'TFR with RF off NAKs', 2)
    d.ok('SENA,TRUE'); time.sleep(0.3)

    # --- Files
    tbs = [(0.25, 30), (0.75, 90)]
    setup_ramp(d, 5, 35, 250, 4000, 'TABLE', tbs, delay=1.25, standby=2)
    r, _ = d.cmd('SAVERAMP')
    check('SAVERAMP ACK', r == 'ACK', r)
    setup_ramp(d, 0, 20, 50, 5000, 'LINEAR', [], delay=0, standby='HOLD')
    r, _ = d.cmd('LOADRAMP')
    check('LOADRAMP ACK', r == 'ACK', r)
    got = [d.get(c) for c in ('GFRSHP', 'GFRSD', 'GFRED', 'GFRTM', 'GFRRATE', 'GFRDLY', 'GFRSTBY', 'GFRTBL')]
    want = ['TABLE', '5.00', '35.00', '250.00', '4000', '1.250', '2.00', '0.2500,30.00,0.7500,90.00']
    check('LOADRAMP restores the settings', got == want, got)

    d.ok('STARTUPCLR')
    expect_nak(d, 'STARTUPADD,XYZ', 'STARTUPADD unknown command NAKs', 1)
    expect_nak(d, 'STARTUPADD,SAVE', 'STARTUPADD SAVE not allowed', 1)
    expect_nak(d, 'STARTUPADD,STARTUPRUN', 'STARTUPADD STARTUPRUN not allowed', 1)
    expect_nak(d, 'STARTUPADD', 'STARTUPADD with nothing NAKs', 2)
    expect_nak(d, 'STARTUPADD,SFRTBL' + ',0.1234567,12.345678' * 32, 'STARTUPADD line > 640 NAKs', 2)
    for c in ('# test startup file', 'LOADRAMP', 'SFRTRG,ACTIVE', 'SFRENA,TRUE', 'DELAY,200', 'SENA,TRUE'):
        d.ok('STARTUPADD,' + c)
    lst = d.cmd('GSTARTUP', until=b'END\r\n')
    lines = lst[1].split('\r\n')[:-2] if lst[0] == 'ACK' else []
    check('GSTARTUP lists the file', lines == ['# test startup file', 'LOADRAMP', 'SFRTRG,ACTIVE', 'SFRENA,TRUE', 'DELAY,200', 'SENA,TRUE'], lst)
    r, _ = d.cmd('STARTUPRUN'); check('STARTUPRUN ACK', r == 'ACK', r)
    check('GSTARTUPST after run', d.get('GSTARTUPST') == 'RAN,5,0,0,0', d.get('GSTARTUPST'))

    # Power up run, via RESET
    d.ok('SFRENA,FALSE'); d.ok('SFRTRG,OFF'); d.ok('SENA,FALSE'); d.ok('SFRSHP,LINEAR')
    d.s.write(b'RESET\n'); d.close(); time.sleep(3)
    d.open(wait=20); time.sleep(5); d.s.reset_input_buffer()
    check('power up: GSTARTUPST RAN,5,0,0,0', d.get('GSTARTUPST') == 'RAN,5,0,0,0', d.get('GSTARTUPST'))
    got = [d.get(c) for c in ('GFRENA', 'GFRTRG', 'GENA', 'GFRSHP', 'GFRTBL')]
    check('power up: ramp loaded, armed, RF on', got == ['TRUE', 'ACTIVE', 'TRUE', 'TABLE', '0.2500,30.00,0.7500,90.00'], got)

    # A failing line and the 32 point table line
    d.ok('SMPWR,10000')
    d.ok('STARTUPADD,SFRSD,500')
    d.ok('STARTUPADD,' + line)
    r, _ = d.cmd('STARTUPRUN'); e = d.get('GERR')
    check('STARTUPRUN with a bad line NAKs', r == 'NAK' and e == '2', (r, e))
    check('GSTARTUPST reports line 7', d.get('GSTARTUPST') == 'RAN,7,1,7,2', d.get('GSTARTUPST'))
    check('32 point table line from the file applied', d.get('GFRTBL') == g)

    d.ok('SSTARTUPENA,FALSE'); check('GSTARTUPENA FALSE', d.get('GSTARTUPENA') == 'FALSE')
    d.ok('SFRENA,FALSE'); d.ok('SFRTRG,OFF')
    d.s.write(b'RESET\n'); d.close(); time.sleep(3)
    d.open(wait=20); time.sleep(5); d.s.reset_input_buffer()
    check('power up with file off: OFF', d.get('GSTARTUPST').startswith('OFF'), d.get('GSTARTUPST'))
    check('power up with file off: ramp mode off', d.get('GFRENA') == 'FALSE')
    d.ok('SSTARTUPENA,TRUE'); check('GSTARTUPENA TRUE', d.get('GSTARTUPENA') == 'TRUE')

    # Clean up: empty startup file, RF off
    d.ok('STARTUPCLR'); d.ok('SENA,FALSE'); d.ok('SFRENA,FALSE')

    n = sum(1 for r in results if r[1])
    print('\n%d of %d passed' % (n, len(results)))
    for r in results:
        if not r[1]: print('FAILED:', r[0], r[2])

if __name__ == '__main__':
    main()
