"""Generate the hub schematic (hub.kicad_sch) for the ESP-NOW bite hub, rev B.

Rev B: the XIAO ESP32-C3 charges the LiPo itself through its BAT pads (no BQ24074,
no second USB-C, no power switch; "off" is deep sleep on the button).

Written in KiCad 7 file format so that both KiCad 7 (Linux CI/cloud) and
KiCad 8/9 (macOS) open it. Usage: python3 gen_hub.py <project dir>
KiCad symbol libraries are taken from $KICAD_SYMBOL_DIR or the usual install paths.
"""
import copy, glob, json, math, os, sys, uuid
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'kicad_bite', '_generator'))
from sexp import parse, dump, Q, find, findall  # noqa: E402

OUT = sys.argv[1]
PROJ = 'hub'
U = 2.54
os.makedirs(OUT, exist_ok=True)


def symdir():
    for d in (os.environ.get('KICAD_SYMBOL_DIR'), os.environ.get('KICAD9_SYMBOL_DIR'),
              os.environ.get('KICAD8_SYMBOL_DIR'), os.environ.get('KICAD7_SYMBOL_DIR'),
              '/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols',
              '/usr/share/kicad/symbols'):
        if d and os.path.isdir(d):
            return d
    raise SystemExit('KiCad symbol library not found; set KICAD_SYMBOL_DIR')


SYM = symdir()


def uid():
    return Q(str(uuid.uuid4()))


ROOT = uid()
_libs = {}


def lib_symbol(lib, name):
    if lib not in _libs:
        tree = parse(open(f'{SYM}/{lib}.kicad_sym').read())[0]
        _libs[lib] = {s[1]: s for s in findall(tree, 'symbol')}
    return _libs[lib][name]


def flatten(lib, name):
    s = lib_symbol(lib, name)
    ext = find(s, 'extends')
    if not ext:
        return copy.deepcopy(s)
    parent = flatten(lib, ext[1])
    pname = parent[1]
    child = {p[1]: p for p in findall(s, 'property')}
    new = ['symbol', Q(name)]
    for e in parent[2:]:
        if isinstance(e, list) and e[0] == 'property':
            new.append(copy.deepcopy(child.pop(e[1], e)))
        elif isinstance(e, list) and e[0] == 'symbol':
            sub = copy.deepcopy(e)
            sub[1] = Q(name + sub[1][len(pname):])
            new.append(sub)
        else:
            new.append(copy.deepcopy(e))
    for p in child.values():
        new.append(copy.deepcopy(p))
    return new


def eff(size=1.27, hide=False, justify=None, bold=False):
    font = ['font', ['size', size, size]]
    if bold:
        font.append('bold')
    e = ['effects', font]
    if justify:
        e.append(['justify'] + justify.split())
    if hide:
        e.append('hide')
    return e


def pin(ptype, x, y, ang, name, num, length=5.08):
    return ['pin', ptype, 'line', ['at', x, y, ang], ['length', length],
            ['name', Q(name), eff()], ['number', Q(num), eff()]]


def custom_symbol(name, ref, value, rect, pins, desc, datasheet=''):
    return ['symbol', Q(name), ['pin_names', ['offset', 1.016]], ['in_bom', 'yes'], ['on_board', 'yes'],
            ['property', Q('Reference'), Q(ref), ['at', rect[0], rect[1] + 1.27, 0], eff(justify='left')],
            ['property', Q('Value'), Q(value), ['at', rect[0], rect[3] - 1.27, 0], eff(justify='left')],
            ['property', Q('Footprint'), Q(''), ['at', 0, 0, 0], eff(hide=True)],
            ['property', Q('Datasheet'), Q(datasheet), ['at', 0, 0, 0], eff(hide=True)],
            ['property', Q('ki_description'), Q(desc), ['at', 0, 0, 0], eff(hide=True)],
            ['symbol', Q(name + '_0_1'),
             ['rectangle', ['start', rect[0], rect[1]], ['end', rect[2], rect[3]],
              ['stroke', ['width', 0.254], ['type', 'default']], ['fill', ['type', 'background']]]],
            ['symbol', Q(name + '_1_1')] + pins]


# XIAO ESP32-C3: same 14-pad module outline and numbering as the sensor's XIAO footprint
CUSTOM = {}
xp = []
for i, (n, nm) in enumerate([('1', 'D0/A0/GPIO2'), ('2', 'D1/GPIO3'), ('3', 'D2/GPIO4'), ('4', 'D3/GPIO5'),
                              ('5', 'D4/SDA/GPIO6'), ('6', 'D5/SCL/GPIO7'), ('7', 'D6/TX/GPIO21')]):
    xp.append(pin('bidirectional', -20.32, 7.62 - 2.54 * i, 0, nm, n))
xp.append(pin('power_in', 20.32, 7.62, 180, '5V', '14'))
xp.append(pin('power_in', 20.32, 5.08, 180, '3V3', '12'))
for i, (n, nm) in enumerate([('11', 'D10/GPIO10'), ('10', 'D9/GPIO9'), ('9', 'D8/GPIO8'), ('8', 'D7/RX/GPIO20')]):
    xp.append(pin('bidirectional', 20.32, -2.54 - 2.54 * i, 180, nm, n))
xp.append(pin('power_in', -5.08, -22.86, 90, 'GND', '13'))
# underside battery pads, numbered as in the official KiCad MCU_Seeed_ESP32C3 symbol/footprint
xp.append(pin('passive', 0, 15.24, 270, 'BAT+', '16'))
xp.append(pin('passive', 5.08, -22.86, 90, 'BAT-', '17'))
CUSTOM['XIAO_ESP32C3'] = custom_symbol(
    'XIAO_ESP32C3', 'U', 'XIAO_ESP32C3', (-15.24, 10.16, 15.24, -17.78), xp,
    'Seeed Studio XIAO ESP32-C3 module', 'https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/')


def get_symdef(lib_id):
    lib, name = lib_id.split(':')
    if lib == 'hub':
        return copy.deepcopy(CUSTOM[name])
    return flatten(lib, name)


items, lib_symbols, parts, pwr_n = [], {}, {}, [0]


def mm(v):
    return round(v * U, 4)


def sym_pins(sd):
    res = {}
    for sub in findall(sd, 'symbol'):
        for p in findall(sub, 'pin'):
            at = find(p, 'at')
            res.setdefault(find(p, 'number')[1], (float(at[1]), float(at[2]), float(at[3])))
    return res


# ------------------------------------------------------------------ exact parts: ref -> (MPN, LCSC number, rating)
BOM = {}
for _refs, _part in {
    'C4': ('CC0603KRX7R9BB104', 'C14663', '50V X7R'), 'C5 C7': ('CL21A226MAQNNNE', 'C45783', '25V X5R'),
    'R10 R11 R13': ('0603WAF1003T5E', 'C25803', '1%'), 'R12': ('0603WAF1000T5E', 'C22775', '1%'),
    'R15 R16': ('0603WAF4701T5E', 'C23162', '1%'),
    'D4': ('B5819W', 'C2943878', '40V 1A'), 'Q1': ('AO3401A', 'C15127', '30V'), 'Q2': ('AO3400A', 'C20917', '30V'),
    'J2': ('JST S2B-PH-SM4-TB', '', ''), 'U2': ('Seeed 113991054', '', ''),
    'SW2': ('TL3342F160QG', 'C2886898', '1.6N; same body: TL3342F260QG C2886894, 2.6N'),
}.items():
    for _r in _refs.split():
        BOM[_r] = _part


class Part:
    def __init__(self, lib_id, ref, value, x, y, fp=None, desc=None, fields='lib', hide_val=False):
        sd = get_symdef(lib_id)
        if lib_id not in lib_symbols:
            emb = copy.deepcopy(sd)
            emb[1] = Q(lib_id)
            lib_symbols[lib_id] = emb
        self.ref = ref
        X, Y = mm(x), mm(y)
        self.pins = {}
        for num, (px, py, ang) in sym_pins(sd).items():
            a = math.radians(ang)
            self.pins[num] = (round(X + px, 4), round(Y - py, 4), -round(math.cos(a)), round(math.sin(a)))
        props = {p[1]: p for p in findall(sd, 'property')}
        power = ref.startswith('#')
        inst = ['symbol', ['lib_id', Q(lib_id)], ['at', X, Y, 0], ['unit', 1],
                ['in_bom', 'no' if power or ref.startswith('JP') else 'yes'], ['on_board', 'no' if power else 'yes'], ['dnp', 'no'],
                ['uuid', uid()]]
        vals = {'Reference': ref, 'Value': value}
        if fp is not None:
            vals['Footprint'] = fp
        if desc is not None:
            vals['Description'] = desc
        vals.update({k: v for k, v in zip(('MPN', 'LCSC', 'Rating'), BOM.get(ref, ())) if v})
        for key in ('Reference', 'Value', 'Footprint', 'Datasheet', 'Description', 'MPN', 'LCSC', 'Rating'):
            lp = props.get(key)
            if key not in vals and not lp:
                continue
            txt = vals.get(key, lp[2] if lp else '')
            hidden = key not in ('Reference', 'Value') or (key == 'Value' and hide_val) or (power and key == 'Reference')
            if lp:
                at = find(lp, 'at')
                px, py = float(at[1]), float(at[2])
            else:
                px, py = 0, 0
            e = eff(hide=hidden)
            if not hidden and fields == 'right':
                px, py, e = 2.54, (1.27 if key == 'Reference' else -1.27), eff(justify='left')
            elif not hidden and isinstance(fields, tuple):
                px, py = fields[0] if key == 'Reference' else fields[1]
                e = eff(justify='left')
            elif not hidden and lp:
                e = copy.deepcopy(find(lp, 'effects'))
            inst.append(['property', Q(key), Q(txt), ['at', round(X + px, 4), round(Y - py, 4), 0], e])
        for num in self.pins:
            inst.append(['pin', Q(num), ['uuid', uid()]])
        inst.append(['instances', ['project', Q(PROJ), ['path', Q('/' + ROOT), ['reference', Q(ref)], ['unit', 1]]]])
        items.append(inst)
        parts[ref] = self

    def p(self, num):
        return self.pins[num]


def wire(*pts):
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        items.append(['wire', ['pts', ['xy', round(x1, 4), round(y1, 4)], ['xy', round(x2, 4), round(y2, 4)]],
                      ['stroke', ['width', 0], ['type', 'default']], ['uuid', uid()]])


def label(x, y, net, d):
    ang = {(-1, 0): 180, (1, 0): 0, (0, -1): 90, (0, 1): 270}[d]
    just = 'right bottom' if ang in (180, 270) else 'left bottom'
    items.append(['label', Q(net), ['at', round(x, 4), round(y, 4), ang], ['fields_autoplaced'],
                  eff(justify=just), ['uuid', uid()]])


def lbl(pr, net, stub=1.0):
    x, y, dx, dy = pr
    ex, ey = x + dx * stub * U, y + dy * stub * U
    wire((x, y), (ex, ey))
    label(ex, ey, net, (dx, dy))


def power(kind, x, y):
    pwr_n[0] += 1
    ref = ('#FLG' if kind == 'PWR_FLAG' else '#PWR') + f'{pwr_n[0]:02d}'
    Part('power:' + kind, ref, kind, x / U, y / U)


def gnd(pr, stub=1.0):
    x, y, dx, dy = pr
    if (dx, dy) == (0, 1):
        wire((x, y), (x, y + stub * U))
        power('GND', x, y + stub * U)
    else:
        # side/top pin: GND symbol right at the stub end, turned to face away from the pin,
        # so the ground never lands on a neighbouring pin's stub
        mx, my = x + dx * stub * U, y + dy * stub * U
        wire((x, y), (mx, my))
        power('GND', mx, my)
        items[-1][2][3] = {(-1, 0): 270, (1, 0): 90, (0, -1): 180}[(dx, dy)]


def flag(net, x, y):
    power('PWR_FLAG', mm(x), mm(y))
    wire((mm(x), mm(y)), (mm(x), mm(y) + U))
    if net == 'GND':
        power('GND', mm(x), mm(y) + U)
    else:
        label(mm(x), mm(y) + U, net, (1, 0))


def nc(pr):
    items.append(['no_connect', ['at', pr[0], pr[1]], ['uuid', uid()]])


def text(x, y, s, size=1.27, bold=False):
    items.append(['text', Q(s), ['at', mm(x), mm(y), 0], eff(size, justify='left top', bold=bold), ['uuid', uid()]])


def frame(x1, y1, x2, y2, title):
    items.append(['rectangle', ['start', mm(x1), mm(y1)], ['end', mm(x2), mm(y2)],
                  ['stroke', ['width', 0], ['type', 'dash']], ['fill', ['type', 'none']], ['uuid', uid()]])
    text(x1 + 0.5, y1 + 0.5, title, 1.8, bold=True)


def two(lib_id, ref, val, x, y, top, bot, fp):
    pr = Part(lib_id, ref, val, x, y, fp=fp, fields='right')
    for num, net in (('1', top), ('2', bot)):
        if net == 'GND':
            gnd(pr.p(num))
        elif net:
            lbl(pr.p(num), net)
    return pr


R = 'Resistor_SMD:R_0603_1608Metric'
C = 'Capacitor_SMD:C_0603_1608Metric'
C8 = 'Capacitor_SMD:C_0805_2012Metric'
LEDFP = 'LED_SMD:LED_0603_1608Metric'
SOT = 'Package_TO_SOT_SMD:SOT-23'

# ============================================================ 1. battery
frame(4, 4, 60, 40, '1. LiPo 1S, защита полярности, делитель')
J2 = Part('Connector_Generic:Conn_01x02', 'J2', 'LiPo JST-PH', 10, 16,
          fp='Connector_JST:JST_PH_S2B-PH-SM4-TB_1x02-1MP_P2.00mm_Horizontal', fields='right',
          desc='LiPo 1S with its own protection board (PCM); 1 = +, 2 = -')
lbl(J2.p('1'), 'BT_P')
gnd(J2.p('2'))
Q1 = Part('Transistor_FET:AO3401A', 'Q1', 'AO3401A', 26, 16, fp=SOT, fields='right')
lbl(Q1.p('3'), 'BT_P')
lbl(Q1.p('2'), 'VBAT')
gnd(Q1.p('1'))
two('Device:R', 'R10', '100k', 40, 14, 'VBAT', 'VBAT_SENSE', R)
two('Device:R', 'R11', '100k', 46, 14, 'VBAT_SENSE', 'GND', R)
two('Device:C', 'C4', '100nF', 52, 14, 'VBAT_SENSE', 'GND', C)
flag('VBAT', 40, 24)
flag('GND', 46, 24)
text(5, 29, 'Аккумулятор — со своей платой защиты (PCM), ток заряда не меньше 0,4 А.\n'
            'Q1 — защита от неверной полярности разъёма.\n'
            'Заряжает сама XIAO: 380 мА по вики Seeed. Перед заказом измерить на своей плате.\n'
            'Выключателя нет: «выключено» = глубокий сон по кнопке. Делитель берёт ~21 мкА всегда.')

# ============================================================ 2. MCU
frame(62, 4, 132, 46, '2. XIAO ESP32-C3: USB-C, зарядка, 3,3 В')
U2 = Part('hub:XIAO_ESP32C3', 'U2', 'XIAO ESP32-C3', 94, 23, fp='hub:XIAO_C3_BAT',
          fields=((-15.24, 12.7), (-15.24, -20.32)))
for num, net in (('2', 'VBAT_SENSE'), ('3', 'MOTOR'), ('4', 'BTN'), ('5', 'SDA'), ('6', 'SCL'),
                 ('12', '3V3'), ('16', 'VBAT')):
    lbl(U2.p(num), net)
for num in ('1', '7', '8', '9', '10', '11', '14'):
    nc(U2.p(num))
gnd(U2.p('13'))
gnd(U2.p('17'))
two('Device:C', 'C5', '22uF', 122, 16, '3V3', 'GND', C8)
flag('3V3', 122, 26)
text(63, 38, 'Прошивка ESP_HUB, окружение hub_rev_b: мотор D2, кнопка D3, OLED D4/D5, батарея D1.\n'
             'D0 (GPIO2) не подключён: это загрузочный вывод ESP32-C3, делителю там не место.\n'
             'BAT+ и BAT- — площадки снизу модуля; паяются сквозь металлизированные пазы с обратной стороны платы.\n'
             'Антенна внешняя, разъём U.FL на модуле.')

# ============================================================ 3. motor
frame(4, 42, 60, 78, '3. Вибромотор (ERM 10 мм, 3 В)')
J3 = Part('Connector_Generic:Conn_01x02', 'J3', 'MOTOR', 10, 52, fp='hub:WIRE_2P', fields='right',
          desc='Wire pads to the coin vibration motor glued to the back cover')
lbl(J3.p('1'), '3V3')
lbl(J3.p('2'), 'MOT_N')
D4 = Part('Device:D_Schottky', 'D4', 'B5819W', 22, 52, fp='Diode_SMD:D_SOD-123', fields='right')
lbl(D4.p('1'), '3V3')
lbl(D4.p('2'), 'MOT_N')
Q2 = Part('Transistor_FET:AO3400A', 'Q2', 'AO3400A', 44, 54, fp=SOT, fields='right')
lbl(Q2.p('3'), 'MOT_N')
lbl(Q2.p('1'), 'Q2_G')
gnd(Q2.p('2'))
two('Device:R', 'R12', '100', 30, 64, 'MOTOR', 'Q2_G', R)
two('Device:R', 'R13', '100k', 36, 64, 'Q2_G', 'GND', R)
two('Device:C', 'C7', '22uF', 44, 66, '3V3', 'GND', C8)
text(5, 73, 'D2 = HIGH → вибрация. R13 держит мотор выключенным при загрузке и во сне.')

# ============================================================ 4. UI: button, OLED
frame(62, 48, 132, 78, '4. Кнопка и OLED SH1106 1,3″')
SW2 = Part('Switch:SW_Push', 'SW2', 'TL3342', 68, 56, fp='Button_Switch_SMD:SW_SPST_TL3342', fields='right')
lbl(SW2.p('1'), 'BTN')
gnd(SW2.p('2'))
J4 = Part('Connector_Generic:Conn_01x04', 'J4', 'OLED', 110, 58, fp='hub:OLED_SH1106_13_HDR',
          fields='right', desc='SH1106 1.3in I2C module; pins 1/2 are GND/VCC or VCC/GND, set by JP1/JP2')
lbl(J4.p('1'), 'OLED_1')
lbl(J4.p('2'), 'OLED_2')
lbl(J4.p('3'), 'SCL')
lbl(J4.p('4'), 'SDA')
two('Device:R', 'R15', '4.7k', 122, 57, '3V3', 'SCL', R)
two('Device:R', 'R16', '4.7k', 127, 57, '3V3', 'SDA', R)
JPFP = 'Jumper:SolderJumper-3_P1.3mm_Open_RoundedPad1.0x1.5mm'
for ref, x, one, mid, three in (('JP1', 80, 'GND', 'OLED_1', '3V3'), ('JP2', 94, '3V3', 'OLED_2', 'GND')):
    jp = Part('Jumper:SolderJumper_3_Open', ref, 'solder', x, 64, fp=JPFP, desc='Solder blob: OLED pin order')
    for num, net in (('1', one), ('2', mid), ('3', three)):
        gnd(jp.p(num)) if net == 'GND' else lbl(jp.p(num), net)
text(63, 71, 'Кнопка к GND, подтяжка в ESP32; она же будит из глубокого сна (D3 = GPIO5).\n'
             'JP1 и JP2 — капля припоя по порядку выводов своего модуля OLED:\n'
             'GND-VCC-SCL-SDA: обе 1-2.   VCC-GND-SCL-SDA: обе 2-3.   Не смешивать!')

text(4, 82, 'ХАБ ПОКЛЁВКИ — схема rev B (2026-12-22)\n\n'
             'Питание: USB-C XIAO → зарядка XIAO → BAT → Q1 → J2 LiPo; 3,3 В — стабилизатор XIAO → OLED, мотор.\n'
             'Убрано из rev A: BQ24074 с обвязкой, второй USB-C, F1, VD1, D3, SW1, светодиоды (41 деталь → 17).\n'
             'Ток хаба и ток зарядки не измерены. Концепт: перед заказом выполнить проверки из README.', 1.5)

sch = ['kicad_sch', ['version', 20230121], ['generator', 'eeschema'], ['uuid', ROOT], ['paper', Q('A3')],
       ['title_block', ['title', Q('Хаб поклёвки на XIAO ESP32-C3 — rev B')], ['date', Q('2026-12-22')],
        ['rev', Q('B')], ['comment', 1, Q('Концепт: перед изготовлением сверить с даташитами')]],
       ['lib_symbols'] + list(lib_symbols.values())]
sch += items
sch += [['sheet_instances', ['path', Q('/'), ['page', Q('1')]]]]
open(f'{OUT}/{PROJ}.kicad_sch', 'w').write(dump(sch) + '\n')

lib = ['kicad_symbol_lib', ['version', 20220914], ['generator', 'kicad_symbol_editor']]
lib += [copy.deepcopy(s) for s in CUSTOM.values()]
open(f'{OUT}/hub.kicad_sym', 'w').write(dump(lib) + '\n')
open(f'{OUT}/sym-lib-table', 'w').write(
    '(sym_lib_table\n  (lib (name "hub")(type "KiCad")(uri "${KIPRJMOD}/hub.kicad_sym")(options "")(descr "Hub symbols"))\n)\n')
open(f'{OUT}/fp-lib-table', 'w').write(
    '(fp_lib_table\n  (lib (name "hub")(type "KiCad")(uri "${KIPRJMOD}/hub.pretty")(options "")(descr "Hub footprints"))\n)\n')
if not os.path.exists(f'{OUT}/{PROJ}.kicad_pro'):
    open(f'{OUT}/{PROJ}.kicad_pro', 'w').write(json.dumps({"meta": {"filename": f"{PROJ}.kicad_pro", "version": 1}}, indent=2))
print('parts:', len([p for p in parts if not p.startswith('#')]), 'items:', len(items))
