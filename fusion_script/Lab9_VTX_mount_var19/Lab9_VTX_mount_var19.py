# -*- coding: utf-8 -*-
"""
Лабораторна робота №9, варіант 19: рама TBS Source Two, VTX Rush Max Solo 2.5W.

Скрипт Autodesk Fusion (Utilities -> Add-Ins -> Scripts and Add-Ins -> "+" -> вибрати цю папку -> Run).
Створює параметричну модель: усі головні розміри - у Modify -> Change Parameters, ескізи мають
розміри та прив'язані до отворів рами. Після запуску модель редагується у Fusion як звичайна.

STEP рами завантажити з https://github.com/ps915/source_two у папку frame_source_two,
яка лежить поруч із папкою fusion_script.

Осі: X - поперек рами, +Y - вперед (камера), Z - вгору.
"""
import adsk.core, adsk.fusion, traceback, os, math, struct

# ------------------------------------------------------------- параметри моделі: ім'я, значення (мм), опис
PARAMS = [
    ('TOP_Z', 36.0, 'висота верхньої поверхні рами'),
    ('VTX_L', 40.0, 'довжина VTX'), ('VTX_W', 24.0, 'ширина VTX'), ('VTX_H', 10.5, 'висота VTX'),
    ('VTX_POS', 18.14, 'від осі задніх гвинтів до центра VTX'),
    ('CLR', 0.3, 'зазор між VTX і стінками'), ('WALL', 2.0, 'товщина стінок'),
    ('BASE_T', 4.0, 'товщина основи'), ('PAD_H', 2.0, 'висота опор (зазор під VTX)'),
    ('WALL_H', 6.0, 'висота стінок над основою'), ('WALL_L', 8.0, 'довжина кутових стінок'),
    ('PAD_X', 2.8, 'опора: розмір уздовж X'), ('PAD_Y', 5.0, 'опора: розмір уздовж Y'),
    ('REAR', 4.16, 'від осі гвинтів до заднього краю'), ('REAR_W', 38.0, 'ширина задньої частини основи'),
    ('SCREW_D', 3.3, 'отвір під гвинт M3'), ('CB_D', 6.4, 'діаметр під головку'), ('CB_H', 2.0, 'глибина під головку'),
    ('WIN_L', 19.0, 'вікно обдуву: довжина'), ('WIN_W', 16.0, 'вікно обдуву: ширина'),
    ('TIE_POS', 10.0, 'стяжка: відстань від осі'), ('TIE_W', 4.0, 'стяжка: ширина паза'),
    ('TIE_S', 1.8, 'стяжка: розмір прорізу'), ('TIE_G', 1.2, 'стяжка: глибина паза знизу'),
    ('FIL_R', 1.5, 'радіус скруглень'), ('TXT_T', 0.8, 'глибина номера варіанта'),
    ('ANT_W', 15.0, 'ширина стійки антени'), ('ANT_END', 17.36, 'від осі гвинтів до кінця консолі'),
    ('TWR_L', 9.0, 'довжина стійки антени'), ('TWR_T', 3.0, 'товщина стінок стійки'),
    ('TWR_H', 18.0, 'висота стійки над основою'), ('SHELF_T', 3.0, 'товщина полиці SMA'),
    ('SMA_D', 6.5, 'отвір під SMA'), ('SMA_POS', 12.86, 'від осі гвинтів до осі SMA'), ('RIB', 4.0, 'розмір ребер консолі'),
    ('CAB_X', 2.5, 'пази під стяжку кабелю: від осі'), ('CAB_W', 1.6, 'пази кабелю: ширина'),
    ('CAB_L', 2.8, 'пази кабелю: довжина'), ('CAB_POS', 4.86, 'від осі гвинтів до пазів кабелю'),
]
VAL = {n: v for n, v, _ in PARAMS}
TEXT, TEXT_H = '19', 5.0

SCREW_X, SCREW_Y = 14.25, -32.144                     # задні стійки рами (лише для пошуку отворів)
MOTORS = [(sx * 69.755, y) for sx in (-1, 1) for y in (-76.885, 93.545)]
PROP_D, PROP_Z0, PROP_Z1 = 127.0, 22.0, 32.0          # 5", висота площини - оцінка

HERE = os.path.dirname(os.path.abspath(__file__))
LAB = os.path.abspath(os.path.join(HERE, '..', '..'))
STEP_PATH = os.path.join(LAB, 'frame_source_two', 'Source Two v0.1.step')
EXPORT_DIR = os.path.join(LAB, 'export')

FO = adsk.fusion.FeatureOperations
NEW, JOIN, CUT = FO.NewBodyFeatureOperation, FO.JoinFeatureOperation, FO.CutFeatureOperation
P3 = adsk.core.Point3D.create
LOG = []


def ev(expr):
    return eval(expr.replace(' mm', ''), {}, VAL)


def vs(expr):
    return adsk.core.ValueInput.createByString(expr)


class Sketch:
    """Ескіз, паралельний XY. Координата = (знак, вираз, база): 'm' - середина між гвинтами, 'c' - центр VTX."""

    def __init__(self, comp, occ, planar, name, refs, need_c=False):
        self.comp, self.name, self.errors = comp, name, []
        self.sk = sk = comp.sketches.addWithoutEdges(planar) if planar.objectType.endswith('BRepFace') else comp.sketches.add(planar)
        sk.name = name
        self.swap = abs(sk.xDirection.x) < 0.5
        self.zc = sk.origin.z * 10
        self.up = 1 if sk.xDirection.crossProduct(sk.yDirection).z > 0 else -1
        L = sk.sketchCurves.sketchLines
        centers = []
        try:
            prox = sk.createForAssemblyContext(occ)
            for e in refs:
                prox.project(e)
            for i in range(sk.sketchCurves.sketchCircles.count):
                ci = sk.sketchCurves.sketchCircles.item(i)
                centers.append(ci.centerSketchPoint)
                ci.isConstruction = True
        except Exception as e:
            self.errors.append('проєкція: %s' % e)
        if len(centers) == 2:
            axis = L.addByTwoPoints(centers[0], centers[1])
        else:
            self.errors.append('немає прив\'язки до отворів рами')
            axis = L.addByTwoPoints(self.pt(-SCREW_X, SCREW_Y), self.pt(SCREW_X, SCREW_Y))
            axis.isFixed = True
        axis.isConstruction = True
        gc = sk.geometricConstraints
        self.ref = {}
        self.pos = {'m': (0.0, SCREW_Y), 'c': (0.0, SCREW_Y + VAL['VTX_POS'])}
        if need_c:
            cl = L.addByTwoPoints(self.pt(0, SCREW_Y), self.pt(*self.pos['c']))
            cl.isConstruction = True
            gc.addMidPoint(cl.startSketchPoint, axis)
            self.align(cl, 'Y')
            self.ref['m'], self.ref['c'] = cl.startSketchPoint, cl.endSketchPoint
            self.dim('m', cl.endSketchPoint, 'Y', 'VTX_POS')
        else:
            p = sk.sketchPoints.add(self.pt(0, SCREW_Y))
            gc.addMidPoint(p, axis)
            self.ref['m'] = p
        self.hor = {}

    def pt(self, x, y):
        q = self.sk.modelToSketchSpace(P3(x / 10.0, y / 10.0, self.zc / 10.0))
        return P3(q.x, q.y, 0)

    def align(self, line, axis):
        gc = self.sk.geometricConstraints
        (gc.addVertical if (axis == 'Y') != self.swap else gc.addHorizontal)(line)

    def dim(self, ref, point, axis, expr):
        try:
            a, b = self.ref[ref].geometry, point.geometry
            o = adsk.fusion.DimensionOrientations
            ori = o.HorizontalDimensionOrientation if (axis == 'X') != self.swap else o.VerticalDimensionOrientation
            n = self.sk.sketchDimensions.count
            t = P3((a.x + b.x) / 2 + 0.25 * (n % 3), (a.y + b.y) / 2 + 0.2 * (n % 7 - 3), 0)
            d = self.sk.sketchDimensions.addDistanceDimension(self.ref[ref], point, ori, t)
            if abs(d.parameter.value * 10 - ev(expr)) > 0.01:
                self.errors.append('розмір %s: %.3f замість %.3f' % (expr, d.parameter.value * 10, ev(expr)))
            d.parameter.expression = expr
        except Exception as e:
            self.errors.append('розмір %s: %s' % (expr, e))

    def poly(self, verts):
        """Замкнений контур з повним набором прив'язок: X від осі, Y від бази."""
        def num(v, k):
            s, ex, ref = v
            return self.pos[ref][k] + s * ev(ex)
        pts = [(num(x, 0), num(y, 1)) for x, y in verts]
        L = self.sk.sketchCurves.sketchLines
        n = len(pts)
        lines = [L.addByTwoPoints(self.pt(*pts[0]), self.pt(*pts[1]))]
        for i in range(1, n - 1):
            lines.append(L.addByTwoPoints(lines[-1].endSketchPoint, self.pt(*pts[i + 1])))
        lines.append(L.addByTwoPoints(lines[-1].endSketchPoint, lines[0].startSketchPoint))
        kind = []
        for i, ln in enumerate(lines):
            a, b = pts[i], pts[(i + 1) % n]
            k = 'Y' if abs(a[0] - b[0]) < 1e-6 else 'X' if abs(a[1] - b[1]) < 1e-6 else None
            kind.append(k)
            if k:
                self.align(ln, k)
        for i, ln in enumerate(lines):
            p, (x, y) = ln.startSketchPoint, verts[i]
            if kind[i] == 'Y':
                self.dim(x[2], p, 'X', x[1])
            elif kind[i] == 'X':
                if y in self.hor:
                    try:
                        self.sk.geometricConstraints.addCollinear(ln, self.hor[y])
                    except Exception as e:
                        self.errors.append('колінеарність: %s' % e)
                else:
                    self.hor[y] = ln
                    self.dim(y[2], p, 'Y', y[1])
            if kind[i] != 'Y' and kind[i - 1] != 'Y':
                self.dim(x[2], p, 'X', x[1])
            if kind[i] != 'X' and kind[i - 1] != 'X':
                self.dim(y[2], p, 'Y', y[1])
        return self

    def rect(self, x1, x2, y1, y2):
        return self.poly([(x1, y1), (x2, y1), (x2, y2), (x1, y2)])

    def pair(self, e1, e2, y1, y2):
        """Два симетричні прямокутники: від e1 до e2 по обидва боки від осі."""
        for s in (1, -1):
            self.rect((s, e1, 'm'), (s, e2, 'm'), y1, y2)
        return self

    def circle(self, x, y, dexpr, center=None):
        c = self.sk.sketchCurves.sketchCircles.addByCenterRadius(center or self.pt(x, y), ev(dexpr) / 20.0)
        try:
            g = c.centerSketchPoint.geometry
            d = self.sk.sketchDimensions.addDiameterDimension(c, P3(g.x + 0.4, g.y + 0.4, 0))
            d.parameter.expression = dexpr
        except Exception as e:
            self.errors.append('діаметр %s: %s' % (dexpr, e))
        return c

    def screw_circles(self, dexpr):
        cc = self.sk.sketchCurves.sketchCircles
        cen = [cc.item(i).centerSketchPoint for i in range(cc.count) if cc.item(i).isReference]
        if len(cen) == 2:
            for p in cen:
                self.circle(0, 0, dexpr, p)
        else:
            for s in (-1, 1):
                self.circle(s * SCREW_X, SCREW_Y, dexpr)

    def extrude(self, expr, op, name, body=None, biggest=False, prof=None):
        if prof is None:
            ps = [self.sk.profiles.item(i) for i in range(self.sk.profiles.count)]
            if biggest:
                ps = [max(ps, key=lambda p: p.areaProperties().area)]
            prof = adsk.core.ObjectCollection.create()
            for p in ps:
                prof.add(p)
        ex = self.comp.features.extrudeFeatures
        inp = ex.createInput(prof, op)
        sgn = -1 if expr.startswith('-') else 1
        e = expr.lstrip('-')
        inp.setDistanceExtent(False, vs(e if sgn * self.up > 0 else '-(%s)' % e))
        if body is not None:
            inp.participantBodies = [body]
        f = ex.add(inp)
        f.name = name
        LOG.append('Ескіз «%s»: розмірів %d, повністю визначений: %s%s' % (
            self.name, self.sk.sketchDimensions.count, 'так' if self.sk.isFullyConstrained else 'ні',
            '; ПОМИЛКИ: ' + ' | '.join(self.errors) if self.errors else ''))
        return f


def new_comp(root, name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def plane_at(comp, expr, name):
    pi = comp.constructionPlanes.createInput()
    pi.setByOffset(comp.xYConstructionPlane, vs(expr))
    p = comp.constructionPlanes.add(pi)
    p.name = name
    p.isLightBulbOn = False
    return p


def face_at(body, z_expr):
    z = ev(z_expr) / 10.0
    fs = [f for f in body.faces if f.geometry.objectType.endswith('Plane')
          and abs(f.geometry.normal.z) > 0.99 and abs(f.pointOnFace.z - z) < 1e-4]
    return max(fs, key=lambda f: f.area)


def fillet_vertical(c, body, corners, name):
    """corners - координати (|x|, y) у мм."""
    col = adsk.core.ObjectCollection.create()
    for e in body.edges:
        if e.startVertex is None or e.endVertex is None:
            continue
        a, b = e.startVertex.geometry, e.endVertex.geometry
        if abs(a.x - b.x) > 1e-4 or abs(a.y - b.y) > 1e-4:
            continue
        if any(abs(abs(a.x * 10) - x) < 0.01 and abs(a.y * 10 - y) < 0.01 for x, y in corners):
            col.add(e)
    inp = c.features.filletFeatures.createInput()
    inp.edgeSetInputs.addConstantRadiusEdgeSet(col, vs('FIL_R'), False)
    c.features.filletFeatures.add(inp).name = name
    LOG.append('%s: %d ребер' % (name, col.count))


# ------------------------------------------------------------- рама
def bbox_mm(b):
    """Габарит у мм як (x, вгору, назад) min/max."""
    x = b.boundingBox
    a, c = x.minPoint, x.maxPoint
    return (a.x * 10, a.z * 10, -c.y * 10, c.x * 10, c.z * 10, -a.y * 10)


def classify_frame(occ):
    """Тіла STEP імпортуються як Body1..BodyN, тому деталі розпізнаються за габаритами (мм)."""
    out = []

    def walk(o):
        for b in o.bRepBodies:
            out.append(b)
        for c in o.childOccurrences:
            walk(c)

    walk(occ)
    parts = []
    for b in out:
        k = bbox_mm(b)
        dx, dy, dz = k[3] - k[0], k[4] - k[1], k[5] - k[2]
        c = ((k[0] + k[3]) / 2, (k[1] + k[4]) / 2, (k[2] + k[5]) / 2)
        kind, label = 'frame', 'part'
        if dy <= 4.2 and max(dx, dz) > 40:
            if c[1] > 30:
                label = 'top_plate_2mm'
            elif c[1] < 2:
                label = 'main_plate_3mm'
            elif dy > 3.5:
                label = 'arm_4mm'
            else:
                label = 'reinforcement_plate_2mm'
        elif 23 < dy < 27 and dx < 7 and dz < 7:
            label = 'standoff_rear' if c[2] > 0 else 'standoff_front'
        elif max(dx, dy, dz) <= 16:
            if dy > 10:
                label = 'screw_M3x12'
                if c[2] > 25 and k[4] > VAL['TOP_Z'] and abs(abs(c[0]) - SCREW_X) < 1.5:
                    label = 'screw_rear_top'
            else:
                label = 'locknut_M3'
        elif c[2] < -30 and c[1] < 30:
            label = 'cam_mount'
        else:
            kind, label = 'accessory', 'accessory_hidden'
        parts.append({'body': b, 'bb': k, 'c': c, 'kind': kind, 'label': label})
    return parts


def import_frame(app, root):
    im = app.importManager
    im.importToTarget(im.createSTEPImportOptions(STEP_PATH), root)
    occ = root.occurrences.item(root.occurrences.count - 1)
    fc = occ.component
    fc.name = 'Рама TBS Source Two'
    # у STEP вгору спрямована вісь Y - ставимо раму на площину XY
    rot = adsk.core.Matrix3D.create()
    rot.setToRotation(math.pi / 2, adsk.core.Vector3D.create(1, 0, 0), P3(0, 0, 0))
    move(fc, [b for b in fc.bRepBodies], rot, 'Орієнтація рами')
    parts = classify_frame(occ)
    for p in parts:
        p['body'].name = p['label']
        if p['kind'] == 'accessory':
            p['body'].isLightBulbOn = False
    tp = [p for p in parts if p['label'] == 'top_plate_2mm'][0]
    k = tp['bb']
    rear = sorted(p['c'][0] for p in parts if p['label'] == 'standoff_rear')
    st = [p['bb'] for p in parts if p['label'].startswith('standoff')][0]
    LOG.append('Рама: %d тіл; пластина %.2f мм, Z %.2f..%.2f, довжина %.2f; між стійками %.2f; стійка %.2f' % (
        len(parts), k[4] - k[1], k[1], k[4], k[5] - k[2], rear[1] - rear[0], st[4] - st[1]))
    up = adsk.core.Matrix3D.create()
    up.translation = adsk.core.Vector3D.create(0, 0, (VAL['BASE_T'] - VAL['CB_H']) / 10.0)
    scr = [p['body'].nativeObject for p in parts if p['label'] == 'screw_rear_top']
    move(fc, scr, up, 'Гвинти через основу')
    # кола двох задніх отворів верхньої пластини - база всіх ескізів
    refs = []
    for e in tp['body'].edges:
        g = e.geometry
        if g.objectType.endswith('Circle3D') and abs(g.center.z * 10 - VAL['TOP_Z']) < 0.01 and 1.4 < g.radius * 10 < 1.6 \
                and abs(abs(g.center.x * 10) - SCREW_X) < 0.05 and abs(g.center.y * 10 - SCREW_Y) < 0.05:
            refs.append(e)
    LOG.append('Отворів рами для прив\'язки: %d; гвинтів піднято: %d' % (len(refs), len(scr)))
    return occ, refs


def move(comp, bodies, matrix, name):
    col = adsk.core.ObjectCollection.create()
    for b in bodies:
        col.add(b)
    mi = comp.features.moveFeatures.createInput2(col)
    mi.defineAsFreeMove(matrix)
    comp.features.moveFeatures.add(mi).name = name


# ------------------------------------------------------------- кріплення VTX
OX, OY = 'VTX_L / 2 + CLR + WALL', 'VTX_W / 2 + CLR + WALL'      # зовнішній контур гнізда
IX, IY = 'VTX_L / 2 + CLR', 'VTX_W / 2 + CLR'                    # внутрішній контур гнізда


def build_mount(root, refs):
    occ = new_comp(root, 'Кріплення VTX')
    c = occ.component
    front, step, rear = (1, OY, 'c'), (-1, OY, 'c'), (-1, 'REAR', 'm')
    slot0, slot1 = (-1, 'VTX_W / 2 + 2 * CLR', 'c'), (-1, 'VTX_W / 2 + 2 * CLR + TIE_S', 'c')
    t0, t1 = 'TIE_POS - TIE_W / 2', 'TIE_POS + TIE_W / 2'
    bottom = plane_at(c, 'TOP_Z', 'Верх рами')

    s = Sketch(c, occ, bottom, 'Контур основи', refs, True)
    R = lambda e: (1, e, 'm')
    Q = lambda e: (-1, e, 'm')
    s.poly([(R(OX), front), (R(OX), step), (R('REAR_W / 2'), step), (R('REAR_W / 2'), rear),
            (Q('REAR_W / 2'), rear), (Q('REAR_W / 2'), step), (Q(OX), step), (Q(OX), front)])
    s.rect(Q('WIN_L / 2'), R('WIN_L / 2'), (-1, 'WIN_W / 2', 'c'), (1, 'WIN_W / 2', 'c'))
    s.pair(t0, t1, slot0, slot1)
    s.screw_circles('SCREW_D')
    body = s.extrude('BASE_T', NEW, 'Основа', biggest=True).bodies.item(0)
    body.name = 'Кріплення VTX'
    base_sketch = s.sk

    s = Sketch(c, occ, face_at(body, 'TOP_Z + BASE_T'), 'Кутові стінки', refs, True)
    for sx in (1, -1):
        for sy in (1, -1):
            X = lambda e: (sx, e, 'm')
            Y = lambda e: (sy, e, 'c')
            s.poly([(X(OX), Y(OY)), (X(OX), Y(IY + ' - WALL_L')), (X(IX), Y(IY + ' - WALL_L')), (X(IX), Y(IY)),
                    (X(IX + ' - WALL_L'), Y(IY)), (X(IX + ' - WALL_L'), Y(OY))])
    s.extrude('WALL_H', JOIN, 'Стінки', body)

    s = Sketch(c, occ, face_at(body, 'TOP_Z + BASE_T'), 'Опори VTX', refs, True)
    for sy in (1, -1):
        s.pair(IX + ' - PAD_X', IX, (sy, IY + ' - PAD_Y', 'c'), (sy, IY, 'c'))
    s.extrude('PAD_H', JOIN, 'Опори', body)

    s = Sketch(c, occ, face_at(body, 'TOP_Z + BASE_T'), 'Під головки гвинтів', refs)
    s.screw_circles('CB_D')
    s.extrude('-CB_H', CUT, 'Заглиблення під головки', body)

    s = Sketch(c, occ, bottom, 'Пази під стяжки', refs, True)
    s.pair(t0, t1, front, slot1)
    s.extrude('TIE_G', CUT, 'Пази знизу', body)

    s = Sketch(c, occ, face_at(body, 'TOP_Z + BASE_T'), 'Номер варіанта', refs)
    a, b = s.pt(-7, SCREW_Y - 0.16 - TEXT_H / 2), s.pt(7, SCREW_Y - 0.16 + TEXT_H / 2)
    ti = s.sk.sketchTexts.createInput2(TEXT, TEXT_H / 10.0)
    ti.setAsMultiLine(P3(min(a.x, b.x), min(a.y, b.y), 0), P3(max(a.x, b.x), max(a.y, b.y), 0),
                      adsk.core.HorizontalAlignments.CenterHorizontalAlignment,
                      adsk.core.VerticalAlignments.MiddleVerticalAlignment, 0)
    ti.fontName = 'Arial'
    ti.textStyle = adsk.fusion.TextStyles.TextStyleBold
    st = s.sk.sketchTexts.add(ti)
    s.extrude('-TXT_T', CUT, 'Номер 19', body, prof=st)

    yc, ym = SCREW_Y + VAL['VTX_POS'], SCREW_Y
    fillet_vertical(c, body, [(ev(OX), yc + ev(OY)), (ev(OX), yc - ev(OY)), (ev('REAR_W / 2'), ym - ev('REAR')),
                              (ev('REAR_W / 2'), yc - ev(OY)), (ev('WIN_L / 2'), yc + ev('WIN_W / 2')),
                              (ev('WIN_L / 2'), yc - ev('WIN_W / 2'))], 'Скруглення кріплення')
    return occ, body, base_sketch


# ------------------------------------------------------------- кріплення антени
def build_antenna(root, refs):
    occ = new_comp(root, 'Кріплення антени')
    c = occ.component
    aw, ai, t0 = 'ANT_W / 2', 'ANT_W / 2 - TWR_T', 'ANT_END - TWR_L'
    Y = lambda e: (-1, e, 'm')
    s = Sketch(c, occ, plane_at(c, 'TOP_Z', 'Верх рами'), 'Консоль', refs)
    half = [(aw + ' + RIB', Y('REAR')), (aw, Y('REAR + RIB')), (aw, Y('ANT_END')), (ai, Y('ANT_END')), (ai, Y(t0))]
    s.poly([((1, x, 'm'), y) for x, y in half] + [((-1, x, 'm'), y) for x, y in reversed(half)])
    s.pair('CAB_X', 'CAB_X + CAB_W', Y('CAB_POS'), Y('CAB_POS + CAB_L'))
    body = s.extrude('BASE_T', NEW, 'Консоль з ребрами', biggest=True).bodies.item(0)
    body.name = 'Кріплення антени'

    s = Sketch(c, occ, face_at(body, 'TOP_Z + BASE_T'), 'Стінки стійки', refs)
    s.pair(ai, aw, Y(t0), Y('ANT_END'))
    s.extrude('TWR_H', JOIN, 'Стійка', body)

    s = Sketch(c, occ, plane_at(c, 'TOP_Z + BASE_T + TWR_H', 'Верх стійки'), 'Полиця SMA', refs)
    s.rect((-1, aw, 'm'), (1, aw, 'm'), Y(t0), Y('ANT_END'))
    h = s.circle(0, SCREW_Y - VAL['SMA_POS'], 'SMA_D')
    s.dim('m', h.centerSketchPoint, 'Y', 'SMA_POS')
    gc = s.sk.geometricConstraints
    (gc.addHorizontalPoints if s.swap else gc.addVerticalPoints)(s.ref['m'], h.centerSketchPoint)
    s.extrude('-SHELF_T', JOIN, 'Полиця', body, biggest=True)
    fillet_vertical(c, body, [(ev(aw), SCREW_Y - ev('ANT_END'))], 'Скруглення стійки')
    return occ, body


# ------------------------------------------------------------- контрольні об'єкти
def cyl(c, name, x, y, d, z0, z1):
    sk = c.sketches.add(plane_at(c, z0, name))
    sk.name = name
    q = sk.modelToSketchSpace(P3(x / 10.0, y / 10.0, ev(z0) / 10.0))
    ci = sk.sketchCurves.sketchCircles.addByCenterRadius(P3(q.x, q.y, 0), d / 20.0)
    sk.sketchDimensions.addDiameterDimension(ci, P3(q.x + 0.5, q.y + 0.5, 0))
    inp = c.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    inp.setDistanceExtent(False, vs(z1))
    f = c.features.extrudeFeatures.add(inp)
    f.name = f.bodies.item(0).name = name
    return f.bodies.item(0)


def build_vtx(root, refs):
    occ = new_comp(root, 'VTX Rush Max Solo')
    c = occ.component
    z0 = 'TOP_Z + BASE_T + PAD_H'
    X = lambda s, e: (s, e, 'm')
    Y = lambda s, e: (s, e, 'c')
    for name, zo, w, y1, y2, h in (
            ('Корпус VTX', z0, 'VTX_L / 2', Y(-1, 'VTX_W / 2'), Y(1, 'VTX_W / 2'), 'VTX_H'),
            ('Зона 6-pin', z0 + ' + 1 mm', '6 mm', Y(1, 'VTX_W / 2'), Y(1, 'VTX_W / 2 + 8 mm'), '7 mm'),
            ('Зона мікрофона', z0 + ' + 2 mm', '4 mm', Y(-1, 'VTX_W / 2'), Y(-1, 'VTX_W / 2 + 5 mm'), '5 mm')):
        s = Sketch(c, occ, plane_at(c, zo, name), name, refs, True)
        s.rect(X(-1, w), X(1, w), y1, y2)
        f = s.extrude(h, NEW, name)
        f.bodies.item(0).name = name
    yc = SCREW_Y + VAL['VTX_POS']
    cyl(c, 'Зона вентилятора', 0, yc, 16, z0 + ' + VTX_H', '0.5 mm')
    face = [f for f in c.bRepBodies.item(0).faces if abs(f.pointOnFace.x * 10 - VAL['VTX_L'] / 2) < 1e-3
            and abs(f.geometry.normal.x) > 0.99][0]
    sk = c.sketches.addWithoutEdges(face)
    sk.name = 'Зона MMCX'
    q = sk.modelToSketchSpace(P3(VAL['VTX_L'] / 20, yc / 10, (ev(z0) + VAL['VTX_H'] / 2) / 10))
    sk.sketchCurves.sketchCircles.addByCenterRadius(P3(q.x, q.y, 0), 0.25)
    inp = c.features.extrudeFeatures.createInput(sk.profiles.item(0), NEW)
    inp.setDistanceExtent(False, vs('8 mm' if sk.xDirection.crossProduct(sk.yDirection).x > 0 else '-8 mm'))
    f = c.features.extrudeFeatures.add(inp)
    f.name = f.bodies.item(0).name = 'Зона MMCX'
    return occ


def build_dummy(root):
    occ = new_comp(root, 'Антена SMA')
    t, y = 'TOP_Z + BASE_T + TWR_H', SCREW_Y - VAL['SMA_POS']
    for name, d, z0, h in (('Корпус SMA', 8, t + ' - SHELF_T - 10 mm', '10 mm'), ('Різьба SMA', 6.35, t + ' - SHELF_T', 'SHELF_T + 8 mm'),
                           ('Гайка SMA', 9.2, t, '2.5 mm'), ('Габарит антени', 20, t + ' + 8 mm', '60 mm')):
        cyl(occ.component, name, 0, y, d, z0, h)
    return occ


def build_props(root):
    occ = new_comp(root, 'Зони пропелерів')
    for i, (x, y) in enumerate(MOTORS):
        b = cyl(occ.component, 'Пропелер %d' % (i + 1), x, y, PROP_D, '%g mm' % PROP_Z0, '%g mm' % (PROP_Z1 - PROP_Z0))
        b.opacity = 0.25
    return occ


def build_print(root, pairs):
    """Копія обох тіл, об'єднана в одну деталь; оновлюється разом з моделлю."""
    occ = new_comp(root, 'Деталь для друку')
    c = occ.component
    for o, b in pairs:
        c.features.copyPasteBodies.add(b.createForAssemblyContext(o))
    col = adsk.core.ObjectCollection.create()
    col.add(c.bRepBodies.item(1))
    c.features.combineFeatures.add(c.features.combineFeatures.createInput(c.bRepBodies.item(0), col)).name = 'Об\'єднання'
    c.bRepBodies.item(0).name = 'Деталь для друку'
    return occ, c.bRepBodies.item(0)


# ------------------------------------------------------------- перевірки
def check_collisions(frame_occ, vtx_occ, mount_occ, ant_occ, props_occ, dummy_occ):
    tbm = adsk.fusion.TemporaryBRepManager.get()

    def bodies(o, tag):
        return [('%s/%s' % (tag, b.name), b) for b in o.bRepBodies]

    A = bodies(mount_occ, 'VTX_mount') + bodies(ant_occ, 'Antenna_mount')
    B = bodies(vtx_occ, 'VTX')
    G = bodies(dummy_occ, 'Antenna')
    C = []
    if frame_occ is not None:
        C = [('Frame/' + p['label'], p['body']) for p in classify_frame(frame_occ) if p['kind'] != 'accessory']
    D = bodies(props_occ, 'Props')

    def overlap(b1, b2):
        k1, k2 = bbox_mm(b1), bbox_mm(b2)
        for i in range(3):
            if k1[i + 3] < k2[i] - 0.01 or k2[i + 3] < k1[i] - 0.01:
                return 0.0
        t1, t2 = tbm.copy(b1), tbm.copy(b2)
        tbm.booleanOperation(t1, t2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return t1.volume * 1000.0 if t1 else 0.0

    pairs = [(x, y) for x in A for y in B + C + D + G] + [(x, y) for x in B + G for y in C + D] \
        + [(x, y) for x in B for y in G] + [(A[0], A[1])]
    hits, errors = [], []
    # контроль методу: VTX з самим собою має дати повний об'єм 40*24*10.5 = 10080 мм3
    ctrl = overlap(B[0][1], B[0][1])
    for (n1, b1), (n2, b2) in pairs:
        try:
            v = overlap(b1, b2)
        except Exception as e:
            errors.append('   %s <-> %s : %s' % (n1, n2, e))
            continue
        if v > 0.001:
            hits.append('   %s <-> %s : %.3f мм3' % (n1, n2, v))
    out = ["Перевірка колізій: %d пар тіл (кріплення, антена, VTX і зони роз'ємів / рама %d тіл / диски пропелерів)"
           % (len(pairs), len(C)), 'Контроль методу (VTX x VTX): %.0f мм3, очікується 10080' % ctrl]
    if errors:
        out.append('! Не вдалося порівняти пар: %d' % len(errors))
        out += errors
    if hits:
        out.append('КОЛІЗІЇ (%d):' % len(hits))
        out += hits
    else:
        out.append('Колізій НЕМАЄ (дотик по площинах не вважається колізією)')
    return out


def plan_clearance():
    yc = SCREW_Y + VAL['VTX_POS']
    pts = [(ev(OX), yc + ev(OY)), (ev(OX), yc - ev(OY)), (VAL['REAR_W'] / 2, SCREW_Y - VAL['REAR']),
           (VAL['ANT_W'] / 2, SCREW_Y - VAL['ANT_END']), (VAL['VTX_L'] / 2 + 8, yc), (10.0, SCREW_Y - VAL['SMA_POS'])]
    return min(math.hypot(mx - x, my - y) - PROP_D / 2 for x, y in pts for mx, my in MOTORS if mx > 0)


def bad_features(design):
    ok = adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState
    return [t.name for t in (design.timeline.item(i) for i in range(design.timeline.count)) if not t.isGroup and t.healthState != ok]


def test_parameters(design, get_body):
    """Змінює параметри, перевіряє, що модель перебудувалась без помилок, і повертає значення."""
    v0 = get_body().volume
    for name, val in (('BASE_T', 5.0), ('WALL', 2.5), ('VTX_L', 42.0), ('TWR_H', 20.0), ('SCREW_D', 3.5)):
        p = design.userParameters.itemByName(name)
        old = p.expression
        p.expression = '%g mm' % val
        adsk.doEvents()
        bb = bbox_mm(get_body())
        LOG.append('Тест %s = %g: об\'єм %.0f -> %.0f мм3, габарит %.1f x %.1f x %.1f, тіл %d, помилки: %s' % (
            name, val, v0 * 1000, get_body().volume * 1000, bb[3] - bb[0], bb[5] - bb[2], bb[4] - bb[1],
            get_body().parentComponent.bRepBodies.count, bad_features(design) or 'немає'))
        p.expression = old
    adsk.doEvents()
    LOG.append('Після повернення: об\'єм %.0f мм3 (було %.0f), помилки: %s' % (
        get_body().volume * 1000, v0 * 1000, bad_features(design) or 'немає'))


def stl_to_bed(path):
    """Зсуває STL так, щоб основа лежала на Z = 0."""
    with open(path, 'rb') as fh:
        d = bytearray(fh.read())
    n = struct.unpack_from('<I', d, 80)[0]
    off = [84 + 50 * i + 12 + 12 * k + 8 for i in range(n) for k in range(3)]
    zs = [struct.unpack_from('<f', d, o)[0] for o in off]
    z0 = min(zs)
    for o, z in zip(off, zs):
        struct.pack_into('<f', d, o, z - z0)
    with open(path, 'wb') as fh:
        fh.write(d)
    return 'STL %s: висота %.2f мм, основа на столі' % (os.path.basename(path), max(zs) - z0)


def colorize(app, design, groups, log):
    try:
        found = {}
        for i in range(app.materialLibraries.count):
            lib = app.materialLibraries.item(i)
            if 'Appearance' not in lib.name:
                continue
            for k in range(lib.appearances.count):
                a = lib.appearances.item(k)
                for color in groups:
                    if color not in found and color in a.name and ('Plastic' in a.name or 'Paint' in a.name):
                        found[color] = a
        for color, occs in groups.items():
            if color not in found:
                log.append('! Немає кольору ' + color)
                continue
            for o in occs:
                if o is None:
                    continue
                for b in o.component.bRepBodies:
                    b.appearance = found[color]
        log.append('Кольори: ' + ', '.join('%s' % a.name for a in found.values()))
    except Exception as e:
        log.append('! Кольори не застосовано: %s' % e)


def shots(app, occs, sketch):
    allp = ('frame', 'vtx', 'mount', 'ant', 'dummy')
    vp = app.activeViewport
    out = os.path.join(EXPORT_DIR, 'images')
    os.makedirs(out, exist_ok=True)

    def shot(fn, show, d):
        for k, o in occs.items():
            o.isLightBulbOn = k in show
        cam = vp.camera
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
        cam.target = P3(0, 0, 4)
        cam.eye = P3(d[0] * 60, d[1] * 60, 4 + d[2] * 60)
        cam.upVector = adsk.core.Vector3D.create(0, 1, 0) if d[0] == d[1] == 0 else adsk.core.Vector3D.create(0, 0, 1)
        cam.isSmoothTransition = False
        cam.isFitView = True
        vp.camera = cam
        adsk.doEvents()
        vp.fit()
        adsk.doEvents()
        vp.saveAsImageFile(os.path.join(out, fn), 1600, 1000)

    for a in (('01_frame.png', ('frame',), (1, -1, 0.8)), ('02_vtx.png', ('vtx',), (0.9, -1, 0.9)),
              ('03_mount_rear.png', ('mount', 'ant'), (0.8, -1, 0.8)), ('04_mount_front.png', ('mount', 'ant'), (-0.8, 1, 0.8)),
              ('05_mount_bottom.png', ('mount', 'ant'), (0.6, -0.8, -1)), ('06_mount_top.png', ('mount', 'ant'), (0, 0, 1)),
              ('07_mount_with_vtx.png', ('mount', 'ant', 'vtx'), (0.9, -1, 0.9)), ('08_assembly.png', allp, (1, -1, 0.7)),
              ('09_assembly_side.png', allp, (1, 0, 0)), ('10_props_top.png', allp + ('props',), (0, 0, 1)),
              ('11_antenna_mount.png', ('ant',), (0.8, -1, 0.6))):
        shot(*a)
    b = occs['mount'].component.bRepBodies.item(0)
    b.isLightBulbOn = False
    sketch.isLightBulbOn = True
    sketch.areDimensionsShown = True
    shot('12_sketch.png', ('mount',), (0, 0, 1))
    sketch.areDimensionsShown = False
    sketch.isLightBulbOn = False
    b.isLightBulbOn = True
    for k, o in occs.items():
        o.isLightBulbOn = k in allp
    vp.fit()


# ------------------------------------------------------------- запуск
def run(context):
    ui = None
    del LOG[:]
    os.makedirs(EXPORT_DIR, exist_ok=True)
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent
        for n, v, t in PARAMS:
            design.userParameters.add(n, vs('%g mm' % v), 'mm', t)

        frame, refs = import_frame(app, root)
        mount, mb, base_sketch = build_mount(root, refs)
        ant, ab = build_antenna(root, refs)
        vtx = build_vtx(root, refs)
        dummy = build_dummy(root)
        props = build_props(root)
        pocc, pb = build_print(root, ((mount, mb), (ant, ab)))
        LOG.append('Тіл у деталі: %d; маса (PETG 1.27): %.1f г; операцій в історії: %d' % (
            pocc.component.bRepBodies.count, pb.volume * 1.27, design.timeline.count))
        LOG.append('Помилки в історії: %s' % (bad_features(design) or 'немає'))
        LOG.append('Найменший зазор у плані до диска пропелера: %.1f мм' % plan_clearance())
        test_parameters(design, lambda: pocc.component.bRepBodies.item(0))
        LOG.extend(check_collisions(frame, vtx, mount, ant, props, dummy))
        colorize(app, design, {'Blue': (vtx,), 'White': (dummy,)}, LOG)

        pocc.isLightBulbOn = False
        em = design.exportManager
        path = os.path.join(EXPORT_DIR, 'Кріплення VTX та антени.stl')
        o = em.createSTLExportOptions(pocc.component.bRepBodies.item(0), path)
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        em.execute(o)
        LOG.append(stl_to_bed(path))
        shots(app, {'frame': frame, 'vtx': vtx, 'mount': mount, 'ant': ant, 'dummy': dummy, 'props': props}, base_sketch)
        em.execute(em.createFusionArchiveExportOptions(os.path.join(EXPORT_DIR, 'Lab9_Rachkevych.f3d'), root))
        LOG.append('Експорт: ' + EXPORT_DIR)
    except Exception:
        LOG.append('ПОМИЛКА:\n' + traceback.format_exc())
    with open(os.path.join(EXPORT_DIR, 'script_log.txt'), 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(LOG))
    if ui:
        ui.messageBox('Готово. Журнал: export/script_log.txt' if 'ПОМИЛКА' not in '\n'.join(LOG) else LOG[-1], 'Lab 9 - варіант 19')
