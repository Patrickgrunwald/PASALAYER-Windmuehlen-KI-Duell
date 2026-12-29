# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["manifold3d==4.0.0", "numpy==2.5.5"]
# ///
"""Holländermühle, ein zusammenhängender Druckauftrag mit drei geschlossenen Schalen.

macOS mit uv: uv run --python 3.12 Windmuehle.py
Alternativ Python 3.12 mit den zwei obigen Abhängigkeiten installieren.
Alle Maße sind Millimeter, alle Z-Werte beziehen sich auf das Druckbett.
X quer (im Blick von der Kurbel nach rechts), Y vom Tisch zur Haube,
Z von der Rotorfront zur Rückseite. Erst beim Export auf der Platte zentrieren.
Die Parameter beschreiben eine abgestimmte Ausführung.
Änderungen an Modul, Achsen und Fuß erfordern eine neue Freigangprüfung.

Fertigungsprüfung:
cad stl dfm Windmuehle.stl --technology fdm --material pla --layer-height 0.2 --nozzle 0.4 --build-volume 220x220x220
"""

import struct
from math import atan, atan2, cos, hypot, pi, radians, sin, sqrt, tan
from pathlib import Path

import numpy as np
from manifold3d import CrossSection as C
from manifold3d import Manifold as M
from manifold3d import OpType

# --------------------------- Hauptmaße -----------------------------------
SCHICHT = 0.20
MODUL = 2.90
Z_AN, Z_AB = 30, 20
EINGRIFF = 20.0
ACHSZUSCHLAG = 0.50
ABSTAND = MODUL * (Z_AN + Z_AB) / 2 + ACHSZUSCHLAG
Y_AN = 49.0
Y_AB = Y_AN + ABSTAND
KOPFHOEHE = 3.0
FUSSTIEFE = 4.1
ZAHNDICKEN_ABZUG = 0.56  # je Rad am Teilkreis, symmetrisch verteilt
FUSS_RADIUS = 0.64
ZAHN_BEGINN = 66.0  # ab hier volle Kopfhöhe
BREITE = 10.0
ZAHN_ENDE = ZAHN_BEGINN + BREITE
PHI_AN = 90.0  # Zahnmitte auf Verbindungslinie
PHI_AB = -90.0 + 180 / Z_AB  # Lückenmitte auf Verbindungslinie

RADIAL = 0.45  # je Seite, zylindrische Laufstellen
WELLE_UNTEN = 6.0  # Radius der durchgehenden Kurbelwelle
ZAPFEN_OBEN = 6.5  # Radius des stehenden Rotorzapfens
BUND = 2.0  # radiale Überhöhung
BUND_ANSTIEG = 2.4  # axiale Rampenlänge
BUND_BREITE = 2.0
AXIAL = 1.0  # je Richtung bei mittiger Lage
BUND_SPALT = AXIAL * BUND / BUND_ANSTIEG
ENTLASTUNG = 0.90  # radial im lastfreien Mittelteil
FUSSFASE = 0.34  # Rücksprung jeder Bettkante an der Passung
LAGER_V = 16.0
LAGER_H = 138.0
KURBEL_RADIUS = 21.0
KURBEL_LAGE = -32.0
GRIFF_RADIUS = 6.2
GRIFF_LAENGE = 26.0
SEGEL_LAENGE = 61.0
SEGEL_LAGE = 53.0
MARKE_D = 4.4
SOCKEL_B = 110.0
SOCKEL_T = 134.0
DACH_H = 162.0
SEGEL_FREI = 65.25
N = 128


# ---------------------- Geometrische Grundformen --------------------------
def flaeche(p):
    q = np.array(p, dtype=float)
    a = q[:, 0] @ np.roll(q[:, 1], -1) - q[:, 1] @ np.roll(q[:, 0], -1)
    return C([q if a > 0 else q[::-1]])


def gruppe(*teile):
    return M.batch_boolean(list(teile), OpType.Add)


def weg(teil, *werkzeuge):
    return M.batch_boolean([teil, *werkzeuge], OpType.Subtract)


def platte(p, z0, z1):
    return M.extrude(p if isinstance(p, C) else flaeche(p), z1 - z0).translate((0, 0, z0))


def quader(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def rund(r, z0, z1, x=0, y=0, n=N):
    return M.cylinder(z1 - z0, r, r, n).translate((x, y, z0))


def dreh(rz, n=N):
    return M.revolve(flaeche(rz), n)


def massiv(rz, n=N):
    return dreh([(0, rz[0][1]), *rz, (0, rz[-1][1])], n)


def paar(s):
    return s + s.mirror((1, 0, 0))


def yz(p, x0, x1):
    # geschlossener YZ-Umriss entlang X
    return platte(p, x0, x1).transform(((0, 0, 1, 0), (1, 0, 0, 0), (0, 1, 0, 0)))


def xz(p, y0, y1):
    return platte(p, y0, y1).transform(((1, 0, 0, 0), (0, 0, 1, 0), (0, 1, 0, 0)))


def um_x(x, y, w, h):
    return C.square((w, h), center=True).translate((x, y))


def kreis(x, y, r, n=64):
    return C.circle(r, n).translate((x, y))


# ----------------------- Evolventenverzahnung -----------------------------
def radien(n):
    r = MODUL * n / 2
    return r - FUSSTIEFE, r * cos(radians(EINGRIFF)), r, r + KOPFHOEHE


def zahnkranz(n, phase):
    """Evolventen in Grundkreisparameter t, radialer Auslauf zum Fußrundbogen.
    Der Fußbogen berührt Grundstrahl und Fußkreis tangential.
    """
    rf, rb, r, ra = radien(n)
    alpha = radians(EINGRIFF)
    h = (pi * MODUL / 2 - ZAHNDICKEN_ABZUG) / (2 * r) + tan(alpha) - alpha
    rr = FUSS_RADIUS
    rt = sqrt((rf + rr) ** 2 - rr**2)
    assert rt < rb
    delta = atan2(rr, rt)
    end = sqrt((ra / rb) ** 2 - 1)
    # Eine Zahnseite von der Fußrundung bis zum Ende der Evolvente
    links = []
    for a in np.linspace(-pi + delta, -pi / 2, 8):
        x, y = rt + rr * cos(a), rr + rr * sin(a)
        links.append((hypot(x, y), h + atan2(y, x)))
    for t in np.linspace(0, end, 27):
        links.append((rb * sqrt(1 + t * t), h - t + atan(t)))
    kopf = links[-1][1]
    w = 2 * pi / n
    assert 0 < kopf < h < h + delta < w / 2
    polar = (
        [(d, -a) for d, a in links]
        + [(ra, a) for a in np.linspace(-kopf, kopf, 5)[1:-1]]
        + list(reversed(links))
        + [(rf, a) for a in np.linspace(h + delta, w - h - delta, 9)[1:-1]]
    )
    p = [
        (d * cos(phi + a), d * sin(phi + a))
        for i in range(n)
        for phi in [radians(phase) + i * w]
        for d, a in polar
    ]
    return flaeche(p)


def rad(n, phase):
    """Selbsttragende Schüssel. Die Stirnzähne entstehen aus der Schräge.
    Spitz zulaufende Öffnungen zwischen den Speichen enden vor dem Zahnfuß.
    """
    gross = n == Z_AN
    rf, _, _, ra = radien(n)
    ri = WELLE_UNTEN if gross else 10.6
    z0 = 18.4 if gross else 40.2
    k = (ra - ri) / (ZAHN_BEGINN - z0)

    # Die Scheibe bleibt nach hinten offen, kein Deckel über den Speichen.
    def plan(rr):
        return z0 + (rr - ri) / k

    rn = rf - 3.2
    steg = 7.8 if gross else 6.6
    # Flache Rückseite an der inneren Fensterkante statt einer scharfen Lippe.
    ri_plan = 12.8 if gross else 14.2
    koerper = dreh(
        [
            (ri - 0.8, z0),
            (ri, z0),
            (ra + 0.35, plan(ra + 0.35)),
            (ra + 0.35, ZAHN_ENDE),
            (rn + 1.0, ZAHN_ENDE),
            (rn, ZAHN_ENDE - 1.0),
            (rn, plan(rn) + steg),
            (ri_plan, plan(ri_plan) + steg),
            (ri - 0.8, plan(ri_plan) + steg),
        ]
    )
    zuschnitt = platte(zahnkranz(n, phase), z0 - 1, ZAHN_ENDE + 1)
    koerper = koerper ^ zuschnitt
    loecher = []
    if gross:
        # Am äußeren Scheitel laufen die beiden Schultern jeder Speiche zusammen.
        lp = [
            (11.8, -1.7),
            (13.5, -2.8),
            (20.5, -4.70),
            (22, -4.70),
            (26, -3.54),
            (30, -2.10),
            (34.6, 0),
            (30, 2.1),
            (26, 3.54),
            (22, 4.7),
            (20.5, 4.7),
            (13.5, 2.8),
            (11.8, 1.7),
        ]
        count = 10
    else:
        lp = [
            (13.3, -1.2),
            (14.6, -2.3),
            (16, -2.3),
            (21.8, 0),
            (16, 2.3),
            (14.6, 2.3),
            (13.3, 1.2),
        ]
        count = 8
    for i in range(count):
        loecher.append(platte(lp, z0 - 1, ZAHN_ENDE + 1).rotate((0, 0, 360 * i / count)))
    return weg(koerper, *loecher)


# ---------------------- Zwei gefangene Gleitlager -------------------------
def sicherung(r, z, loch):
    """Paar aus ringförmiger Verdickung und innen umlaufender Nut.
    Beide Druckrichtungen werden mit der gleichen 5:6-Schräge gedruckt.
    """
    s = BUND_SPALT if loch else 0
    a = z + BUND_ANSTIEG
    b = a + BUND_BREITE
    c = b + BUND_ANSTIEG
    d = 0.8
    if not loch:
        return [(r, z), (r + BUND, a), (r + BUND, b), (r, c)]
    return [
        (r + RADIAL, z - d),
        (r + s, z),
        (r + BUND + s, a),
        (r + BUND + s, b),
        (r + s, c),
        (r + RADIAL, c + d),
    ]


def bett(r, loch):
    q = r + RADIAL if loch else r
    return [(q + (FUSSFASE if loch else -FUSSFASE), 0), (q, 0.6)]


def lager_unten():
    r = WELLE_UNTEN
    loch = [
        (r + RADIAL + FUSSFASE, -1),
        *bett(r, True),
        *sicherung(r, 6.4, True),
        (r + RADIAL, LAGER_V - 0.6),
        (r + RADIAL + 0.38, LAGER_V),
        (r + RADIAL + 0.38, LAGER_V + 1),
    ]
    return massiv(loch)


def kurbel():
    # Gebogener Übergang von der Welle in den räumlich schrägen Kurbelarm.
    r, w = WELLE_UNTEN, KURBEL_RADIUS
    a = LAGER_H + 2.8
    b = a + 26.0
    hals = massiv(
        [
            *bett(r, False),
            *sicherung(r, 6.4, False),
            (r, 23),
            (8.2, 26),
            (8.2, 104),
            (r, 113),
            (r, a),
            (6.6, a + 2.0),
            (6.6, a + 10.2),
            (5.5, a + 11.6),
        ]
    )
    arm = M.batch_hull([rund(6.6, a + 2.0, a + 10.2), rund(5.6, b, b + 7.6, w)])
    t = b + 7.6
    g = GRIFF_RADIUS
    griff = massiv(
        [
            (5.55, b + 2.0),
            (5.55, t),
            (5.0, t + 1.4),
            (5.0, t + 3.0),
            (g, t + 5.6),
            (g, t + 6.6),
            (g - 0.5, t + 7.2),
            (g - 0.5, t + GRIFF_LAENGE - 5.0),
            (g, t + GRIFF_LAENGE - 4.2),
            (g, t + GRIFF_LAENGE - 1.4),
            (g - 1.4, t + GRIFF_LAENGE),
        ]
    ).translate((w, 0, 0))
    return (gruppe(hals, arm, griff).rotate((0, 0, KURBEL_LAGE)) + rad(Z_AN, PHI_AN)).translate(
        (0, Y_AN, 0)
    )


def zapfen():
    r = ZAPFEN_OBEN
    z = ZAHN_ENDE
    return massiv(
        [*bett(r, False), *sicherung(r, 10, False), (r, z + 2.4), (r + 5, z + 8.4), (r + 5, z + 15)]
    ).translate((0, Y_AB, 0))


def fluegel():
    """Vier Gittersegel mit durchgehender Rute und einem Loch im äußeren Brett."""
    ende = SEGEL_LAENGE
    p = flaeche(
        [
            (7, -3.0),
            (ende - 1.0, -3.0),
            (ende, -2.0),
            (ende, 12.6),
            (ende - 1.1, 13.7),
            (16.2, 9.1),
            (16.2, 1.6),
            (7, 1.6),
        ]
    )

    # Zwei sich zum Rand verbreiternde Gitterfelder je Reihe
    def rand(u):
        return 9.1 + (u - 16.2) * 4.6 / (ende - 1.1 - 16.2)

    def mitte(u):
        return (rand(u) + 1.4) * 0.5

    for a, b in [(18.2, 23.7), (25.2, 30.7), (32.2, 37.7), (39.2, 44.7), (46.2, ende - 8.8)]:
        p = p - flaeche([(a, 1.6), (b, 1.6), (b, mitte(b) - 0.73), (a, mitte(a) - 0.73)])
        p = p - flaeche(
            [(a, mitte(a) + 0.73), (b, mitte(b) + 0.73), (b, rand(b) - 1.5), (a, rand(a) - 1.5)]
        )
    spar = flaeche(
        [(8, -3.0), (ende - 1.0, -3.0), (ende, -2.0), (ende, 1.6), (14, 1.6), (11, 3.8), (8, 3.8)]
    )
    segel = platte(p, 0, 2.4) + platte(spar, 0, 3.6)
    segel += platte(
        [
            (ende - 7.3, 1.50),
            (ende, 1.5),
            (ende, 12.6),
            (ende - 1.1, 13.7),
            (ende - 7.3, rand(ende - 7.3)),
        ],
        0,
        3.0,
    )
    teile = []
    for i in range(4):
        s = segel
        if not i:
            s = s - rund(MARKE_D / 2, -1, 5, ende - 3.85, 7.2, 64)
        teile.append(s.rotate((0, 0, SEGEL_LAGE + i * 90)))
    return gruppe(*teile)


def rotor():
    r = ZAPFEN_OBEN
    a, b = 10.6, ZAHN_ENDE
    # Stellring und zwei kurze Laufflächen, dazwischen ein entlastetes Rohr
    aussen = [
        (12.7, 0),
        (12.7, 3.6),
        (11.6, 5.8),
        (11.6, 18.3),
        (a, 19.5),
        (a, 48.6),
        (12.6, 51.4),
        (12.6, 55.0),
        (10.4, 57.6),
        (10.4, b - 1.4),
        (9.0, b),
    ]
    bohrung = [
        (r + RADIAL + FUSSFASE, -1),
        *bett(r, True),
        *sicherung(r, 10, True),
        (r + RADIAL, 19.0),
        (r + ENTLASTUNG, 20.0),
        (r + ENTLASTUNG, b - 10),
        (r + RADIAL, b - 9),
        (r + RADIAL, b - 0.6),
        (r + RADIAL + 0.4, b),
        (r + RADIAL + 0.4, b + 1),
    ]
    return (gruppe(fluegel(), massiv(aussen), rad(Z_AB, PHI_AB)) - massiv(bohrung)).translate(
        (0, Y_AB, 0)
    )


# ---------------------- Sockel und Windmühlenhaus -------------------------
def bogen(x, y, w, h, rahmen=0):
    """Halbrunder Tür- oder Fenstersturz, h ist die Höhe der geraden Laibung."""
    return kreis(x, y + h, w / 2 + rahmen) + um_x(
        x, y + (h - rahmen) / 2, w + 2 * rahmen, h + rahmen
    )


def gravur(a, b):
    # 0,40 mm tiefer Schlitz mit zwei in +Z schließenden Flanken
    return [(a, -1), (b, -1), (b, 0.4), ((a + b) / 2, 1.2), (a, 0.4)]


def halbbogen(x, y, h, ri, ra):
    # Bogen und zwei senkrechte Fugen. Die Flanken tragen sich selbst.
    sturz = dreh(gravur(ri, ra), 96).translate((x, y + h, 0))
    sturz = sturz ^ quader(x - ra - 1, x + ra + 1, y + h, y + h + ra + 1, -2, 2)
    return gruppe(
        sturz,
        xz(gravur(x + ri, x + ra), y, y + h),
        xz(gravur(x - ra, x - ri), y, y + h),
        yz(gravur(y - 1.1, y), x - ri + 1.25, x + ri - 1.25),
    )


def fassade():
    # Alle Sprossen, die Haustür und die Mauer stehen selbst auf der Platte.
    wand = um_x(0, 32, 84, 64)
    wand -= kreis(0, Y_AB, SEGEL_FREI, 192)
    fenster = C()
    for x in (-25, 25):
        o = bogen(x, 16, 11, 14)
        o -= um_x(x, 26, 1.65, 24)
        o -= um_x(x, 23, 14, 1.65)
        o -= um_x(x, 30, 14, 1.65)
        fenster += o
        o = bogen(x, 46.6, 7.3, 4.0)
        o -= um_x(x, 50, 1.5, 12)
        o -= um_x(x, 50.4, 10, 1.35)
        fenster += o
    tuer = bogen(0, 4.6, 17.4, 19.5)
    tuer -= um_x(0, 15, 17.4, 19.6)
    tuer -= um_x(0, 29, 1.65, 12)
    mauer = platte(wand - fenster - tuer, 0, 4.6)
    fugen = [halbbogen(x, 14.75, 15.25, 6.75, 7.9) for x in (-25, 25)]
    fugen += [
        halbbogen(0, 7.6, 16.5, 10.05, 11.2),
        yz(gravur(22.4, 23.6), -7.7, 7.7),
        yz(gravur(40.45, 41.55), -32.75, 32.75),
        dreh(gravur(7.7, 8.8), 96).translate((0, Y_AN, 0)),
    ]
    for x in [-8.35, -5.55, -2.8, 0, 2.8, 5.55, 8.35]:
        for y1, y2 in [(8.6, 9.7), (11.3, 18.7), (20.3, 21.4)] if abs(x) > 4 else [(8.6, 21.4)]:
            fugen.append(xz(gravur(x - 0.5, x + 0.5), y1, y2))
    for s in (-1, 1):
        fugen.append(xz(gravur(34.55 * s - 0.55, 34.55 * s + 0.55), 9, 53))
    return weg(mauer, *fugen)


def frontlager():
    # Der volle Kragen sitzt an der Vorderwand, die oberen Bögen laufen
    # vom gekrümmten Blattausschnitt mit der Druckhöhe nach hinten zurück.
    b = massiv([(13, 0), (13, 5.2), (11, 9.8), (11, LAGER_V)]).translate((0, Y_AN, 0))
    schnitt = massiv([(SEGEL_FREI, -1), (SEGEL_FREI, 5.6), (SEGEL_FREI - 11, 18)], 192).translate(
        (0, Y_AB, 0)
    )
    return b - schnitt


def sohle():
    # Eine durchgehende Platte mit einer vertieften Rinne unter dem Zahnkranz.
    x = SOCKEL_B / 2
    z = SOCKEL_T
    kontur = [(43, 0), (x, 16), (x, z - 16), (40, z), (-40, z), (-x, z - 16), (-x, 16), (-43, 0)]
    so = xz(kontur, 0, 7.6)
    mulde = yz([(2.2, 52), (2.2, 81), (9.2, 92), (10, 92), (10, 38), (9.2, 38)], -34, 34)
    # Durchgehendes Fenster direkt unter den tiefsten Zahnspitzen.
    fenster = xz([(0, 41), (15, 59), (15, 84), (0, 106), (-15, 84), (-15, 59)], -1, 12)
    return weg(so, mulde, fenster)


def raute(u, v, a, b):
    return flaeche([(u - a, v), (u, v - b), (u + a, v), (u, v + b)])


def galerie():
    """Die Schürze wächst aus der vorderen Wand. Aus dem Laufsteg
    gehen die geneigten Kreuzstreben und schließlich der Handlauf hervor.
    """
    deck = yz(
        [
            (54.0, 0),
            (56.65, 0),
            (56.65, 5.8),
            (70.4, 22.8),
            (70.4, 28.0),
            (67.6, 28.0),
            (67.6, 24.8),
            (54.0, 8),
        ],
        -43,
        43,
    )
    deck = deck ^ xz([(-41, 0), (41, 0), (43, 3), (43, 32), (-43, 32), (-43, 3)], 0, 90)
    g = yz(
        [(68.2, 21.6), (69.40, 21.6), (82.2, 39.8), (82.2, 42.8), (79.8, 42.8), (68.2, 26.8)],
        -59.8,
        59.8,
    )
    # Die Rauten wachsen nach oben zusammen. Neigung der Linien in Z > 45°.
    fen = C()
    for j in [*range(-4, 5), -6, 6]:
        fen += raute((9.15 if abs(j) < 6 else 8.86) * j, 75.2, 3.44, 3.96)
    g = g - platte(fen, 19, 46)
    brett = xz([(42, 0), (61.4, 0), (61.4, 119), (46.5, 119), (46.5, 40), (42, 30)], 67.6, 70.4)
    # Seitenwange mit Rautengitter, untere und obere Gurte
    w = um_x(75.4, 59.5, 13.6, 119)
    for j in range(12):
        w -= raute(75.2, 5.6 + 9.8 * j, 3.96, 4.05)
    w = yz(w, 58.4, 61.4)
    st = platte([(36.6, 45), (40.8, 45), (60.8, 67.8), (55.3, 68.2)], 0, 4.2)
    return gruppe(deck, g, paar(gruppe(brett, w, st)))


def wange():
    # Zweifach gefaltete Trapezwange
    h = [
        (53, 0),
        (52.7, 54),
        (50.6, 67),
        (44.5, 86),
        (38.4, 119),
        (34, 119),
        (40.1, 86),
        (46.9, 67),
        (49.0, 54),
        (49.25, 0),
    ]
    eck = xz([(0, 0), (42, 0), (56, 19.2), (56, 110), (41, SOCKEL_T), (0, SOCKEL_T)], 0, 125)
    ieck = xz([(0, 0), (35.5, 0), (53, 24), (53, 103), (33, SOCKEL_T), (0, SOCKEL_T)], 0, 125)
    a = eck ^ platte([(0, 0), *h[:5], (0, 119)], 0, SOCKEL_T)
    a = a - (ieck ^ platte([(0, 0), *reversed(h[5:]), (0, 119)], -1, SOCKEL_T + 1))
    a = a ^ yz(
        [(0, 0), (64, 0), (64, 5.8), (67.8, 11.8), (119, 71.8), (119, SOCKEL_T), (0, SOCKEL_T)],
        0,
        65,
    )
    a = a - massiv([(SEGEL_FREI, -1), (SEGEL_FREI, 5.6), (SEGEL_FREI - 12, 20)], 192).translate(
        (0, Y_AB, 0)
    )
    # Seitliche Bleiglasfenster mit Kreuz und Laibung
    for z in [33.0, 66.0, 99.0]:
        p = C()
        for i in [-1, 1]:
            for j in [-1, 1]:
                p += raute(26 + i * 5.2, z + j * 4.65, 3.65, 3.91)
        rahmen = xz(
            [
                (51.5, z - 10.0),
                (52.7, z - 10.0),
                (54.4, z - 7.9),
                (54.4, z + 8.0),
                (52.7, z + 10.0),
                (51.5, z + 10.0),
            ],
            14,
            38.0,
        )
        a = (a + rahmen) - yz(p, 45, 56)
    # Licht fällt seitlich auf den Eingriff. Keine waagerechten Stürze.
    licht = raute(97.8, 72, 9.1, 10.6)
    for z in [53.8, 90.2]:
        licht += raute(97.8, z, 4.6, 5.25)
    return a - yz(licht, 30, 58)


def hinterlager():
    # Die Aufnahme wächst von zwei Wandwangen zur Mitte. Der Achssitz wird
    # erst in der Schlussphase vollständig rund. Das Fenster darüber bleibt frei.
    z0 = ZAHN_ENDE + 2.6
    m = SOCKEL_T
    rampe = xz(
        [(49.4, z0), (50.6, z0), (50.6, 106), (37.0, m), (0, m), (0, z0 + 53)], Y_AN - 10, Y_AN + 10
    )
    form = platte(
        [
            (0, Y_AN - 11),
            (10, Y_AN - 11),
            (38, Y_AN - 6.5),
            (53.5, Y_AN - 10),
            (53.5, Y_AN + 10),
            (38, Y_AN + 6.5),
            (10, Y_AN + 11),
            (0, Y_AN + 11),
        ],
        z0,
        m,
    )
    # Breiter Zapfenrand. Der Lagersitz ist bis auf die Einlauffase
    # über 5,8 mm axial auf dem gesamten Umfang geschlossen.
    kragen = massiv([(9.8, m - 0.5), (9.8, LAGER_H - 0.8), (9.0, LAGER_H)])
    gehaeuse = paar(rampe ^ form) + kragen.translate((0, Y_AN, 0))
    sitz = massiv(
        [
            (WELLE_UNTEN + 1.6, z0 - 1),
            (WELLE_UNTEN + 1.6, 121),
            (WELLE_UNTEN + RADIAL, 123),
            (WELLE_UNTEN + RADIAL, LAGER_H - 0.6),
            (WELLE_UNTEN + 0.85, LAGER_H),
            (WELLE_UNTEN + 0.85, LAGER_H + 1),
        ]
    )
    return gehaeuse - sitz.translate((0, Y_AN, 0))


def stuetze():
    # Zwei Streben aus den Galerieecken zur Traufe tragen die offene Haube.
    # An jeder Stirnseite der Strebe beträgt der Weg pro Schicht unter 0,20.
    def punkte(xlo, xhi, ylo, yhi, z):
        return [(x, y, z) for x in (xlo, xhi) for y in (ylo, yhi)]

    beg = punkte(52.9, 59.2, 78.0, 82.2, 0)
    end = punkte(34.15, 40.45, 115.0, 119.2, 54)
    return gruppe(
        M.hull_points(beg + punkte(52.9, 59.2, 78.0, 82.2, 6.1)),
        M.hull_points(
            punkte(52.9, 59.2, 78.0, 82.2, 6) + end + punkte(34.15, 40.45, 115.0, 119.2, 74)
        ),
    )


def haube():
    t = DACH_H
    # Vorderkante der Haube aus der Traufe, Mitte aus dem Rücken des Zapfens.
    linie = [
        (42.4, 116.2),
        (42.4, 119.8),
        (39.7, 121.5),
        (37.4, 125),
        (35.8, 131.4),
        (34.0, 137.4),
        (30.8, 144),
        (26.3, 149.5),
        (20.1, 154.6),
        (14.6, 157.5),
        (8, 159.5),
        (5.5, t - 1.6),
        (3.8, t),
    ]
    kontur = linie + [(-x, y) for x, y in reversed(linie)]
    hull = platte(kontur, 0, SOCKEL_T - 3)
    keim = massiv([(ZAPFEN_OBEN, ZAHN_ENDE + 2.4), (61, ZAHN_ENDE + 64.4)], 192).translate(
        (0, Y_AB, 0)
    )
    kopf = hull ^ keim
    rand = platte(
        [
            *linie,
            (0, t),
            (0, t - 4.2),
            (6, 155.4),
            (13.5, 153.4),
            (18.9, 151.0),
            (24.6, 146.5),
            (28.55, 141.8),
            (31.6, 136.2),
            (33.65, 130),
            (34.5, 123),
            (34.6, 116.2),
        ],
        0,
        SOCKEL_T - 3,
    )
    kron = massiv([(1.32, 54), (70, 145)], 112).translate((37.3, 117.6, 0))
    r = rand ^ kron
    # Freier Raum neben dem Kopfkreis
    haube_fest = gruppe(kopf, paar(r + stuetze()), zapfen())
    # Rückseitige Kassetten. Sie werden an der Oberseite der bereits
    # geschlossenen Rückwand ausgespart.
    y0 = 138.5
    o = kreis(0, y0, 9.5, 96)
    o -= um_x(0, y0, 1.9, 22)
    o -= um_x(0, y0, 22, 1.9)
    o += kreis(0, y0, 12.5, 96) - kreis(0, y0, 11.1, 96)
    o += um_x(0, 120, 70, 1.2)
    for seite in [-1, 1]:
        for i in range(3):
            o += um_x(seite * (24.6 - i), 129 + i * 4.5, 13.2 - i * 2.0, 1.6)
    return haube_fest - platte(o, SOCKEL_T - 4.8, SOCKEL_T)


def haus():
    return gruppe(
        sohle(), fassade(), frontlager(), galerie(), paar(wange()), hinterlager(), haube()
    ) - lager_unten().translate((0, Y_AN, 0))


# ------------------------- Binäre STL -------------------------------------
def bauteile():
    # Plausibilitätskontrollen für die gewählten Parameter. Der Test am
    # exportierten Netz in Pruefen.py untersucht die tatsächlichen Konturen.
    assert abs(ABSTAND - (Y_AB - Y_AN)) < 1e-7 and Y_AN < DACH_H / 3
    assert min(BUND - RADIAL, BUND_BREITE, RADIAL, AXIAL) > 0
    assert FUSSTIEFE + ACHSZUSCHLAG - KOPFHOEHE > 2 * RADIAL
    assert ABSTAND < sum(radien(n)[-1] for n in (Z_AB, Z_AN))
    assert ZAHN_ENDE + AXIAL < LAGER_H
    assert KURBEL_RADIUS + GRIFF_RADIUS < Y_AN
    assert SEGEL_FREI > hypot(SEGEL_LAENGE, 13.7) + RADIAL
    assert all(
        abs(q / SCHICHT - round(q / SCHICHT)) < 1e-6
        for q in (LAGER_V, LAGER_H, ZAHN_BEGINN, ZAHN_ENDE, GRIFF_LAENGE)
    )
    return (haus(), kurbel(), rotor())


def export(pfad, teile):
    # Kein Slicerformat und keine Einzelplatzierung. Nur eine gemeinsame
    # Translation auf die Plattenmitte. Die Triangulation bleibt orientiert.
    minmax = np.array([s.bounding_box() for s in teile])
    klein, gross = minmax[:, :3].min(axis=0), minmax[:, 3:].max(axis=0)
    assert klein[2] == 0 and max(gross - klein) <= 220
    move = np.r_[128 - (klein[:2] + gross[:2]) / 2, 0.0]
    print("Bauvolumen [mm]", (gross - klein).round(4), "Versatz", move)
    ausgabe = []
    for i, (name, s) in enumerate(zip(("Stator", "Kurbel", "Rotor"), teile)):
        print(name, "Dreiecke", s.num_tri(), "Volumen in mm³", round(s.volume(), 2))
        assert len(s.decompose()) == 1 and s.volume() > 0 and not s.is_empty()
        for other in teile[:i]:
            assert (other ^ s).is_empty()
            print("  Abstand [mm]", round(other.min_gap(s, 5), 4))
        mesh = s.to_mesh64()
        v = (mesh.vert_properties[:, :3] + move).astype("<f4")
        a = v[mesh.tri_verts]
        n = np.cross(a[:, 1].astype(float) - a[:, 0], a[:, 2].astype(float) - a[:, 0])
        b = np.linalg.norm(n, axis=1)
        if not np.all(b > 0):
            raise RuntimeError(f"Entartete Dreiecke in {name}: {(b == 0).sum()}")
        ar = np.zeros(len(a), dtype=[("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        ar["n"] = n / b[:, None]
        ar["v"] = a
        ausgabe.append(ar)
    with Path(pfad).open("wb") as f:
        f.write(
            b"Windmuehle | mm | P2S | 0.20 | plane Z=0 | single object / 3 shells".ljust(80, b" ")
        )
        f.write(struct.pack("<I", sum(map(len, ausgabe))))
        for a in ausgabe:
            f.write(a.tobytes())


if __name__ == "__main__":
    export(Path(__file__).with_name("Windmuehle.stl"), bauteile())
