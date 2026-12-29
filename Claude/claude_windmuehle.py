#!/usr/bin/env python3
"""
Print-in-Place-Turmwindmuehle  ->  Windmuehle.stl  (Einheit: Millimeter)

Aufruf:         python3 windmuehle.py [Zielordner]
Abhaengigkeiten: Python >= 3.10, numpy, manifold3d (allgemeine CSG-Bibliothek)

Koordinaten = DRUCKLAGE
  x = Breite, y = spaetere Hoehe ueber dem Tisch, z = Hoehe ueber dem Druckbett
  z = 0 ist die Vorderseite (Fluegelebene), y = 0 ist die spaetere Standflaeche.
  Betriebslage: Modell so kippen, dass +y nach oben zeigt.

Drei Koerper, die alle auf dem Druckbett beginnen:
  GEHAEUSE  Sockel, Turm, Haube, fester Rotorzapfen, Kurbellager
  ROTOR     vier Fluegel + Nabe + Zahnrad Z_ROTOR
  KURBEL    Welle + Zahnrad Z_KURBEL + Kurbelarm + Griff
"""
import math, os, struct, sys
import numpy as np
from manifold3d import Manifold, CrossSection, JoinType, OpType

# ------------------------------------------------------------- Parameter ---
# Getriebe
MODUL            = 2.0
EINGRIFFSWINKEL  = 20.0      # Grad
Z_KURBEL         = 42
Z_ROTOR          = 28
KOPF_FAKTOR      = 1.0       # Kopfhoehe / Modul
FUSS_FAKTOR      = 1.4       # Fusshoehe / Modul -> Kopfspiel 0,8 mm
FLANKENSPIEL     = 0.75      # gesamt, am Teilkreis (0,375 je Flanke in Druckstellung)
ACHSABSTAND      = MODUL * (Z_KURBEL + Z_ROTOR) / 2
Z_ZAHN_VOLL      = 43.6      # ab hier volles Zahnprofil (darunter Schraege)
Z_ZAHN_OBEN      = 51.6      # Oberkante beider Zahnraeder

# Lage der Achsen (Hoehe ueber dem Tisch)
Y_KURBEL         = 48.0
Y_ROTOR          = Y_KURBEL + ACHSABSTAND

# Spaltmasse
SPIEL_RADIAL     = 0.35      # je Seite, zylindrische Lager (Durchmesser: 0,70)
SPIEL_KEGEL      = 0.57      # axial/radial gemessen an 45-Grad-Kegeln (senkrecht 0,40)
SPIEL_FREI       = 1.2       # Mindestluft an Stellen ohne Lagerfunktion

# Rotor / fester Zapfen
R_ZAPFEN         = 7.5
R_ZAPFEN_BUND    = 12.0
R_FLUEGEL        = 59.0      # Flugkreisradius
R_NABE           = 17.5
R_ROTORHALS      = 14.0
D_RUTE           = 4.0       # Dicke Hauptholm (z)
D_SEGEL          = 2.4       # Dicke Gitter (z)
B_STAB           = 1.8       # Breite der Gitterstaebe
D_MARKE          = 7.0       # Zaehlmarke: Loch in genau einer Fluegelspitze
WINKEL_FLUEGEL   = 45.0      # Startstellung (X-Stellung)

# Kurbel
R_WELLE          = 6.0
R_FUSS           = 9.5
R_BUND           = 9.5
R_GRIFFKREIS     = 22.0
R_GRIFF          = 5.0
L_GRIFF          = 26.0
WINKEL_KURBEL    = 90.0      # Startstellung, 90 = nach oben (+y)

# Gehaeuse
TIEFE            = 91.5
WAND             = 2.6
BODEN            = 2.6
FRONT            = 3.0
W_SOCKEL         = 49.5      # halbe Breite
W_48             = 48.8      # halbe Breite in Hoehe 48
TAPER            = 0.20      # Verjuengung je Seite und mm Hoehe
FASE_VORN        = 9.0       # Breite x der vorderen Eckschraege
FASE_VORN_Z      = 15.0      # Hoehe z der vorderen Eckschraege (31 Grad Ueberhang)
FASE_HINTEN      = 8.0
UEBERHANG        = 1.3       # tan(52,4 Grad): radialer Zuwachs je mm Hoehe (Kurbelarm, Lagerarme)
UEBERHANG_SPEICHE= 1.15      # tan(49,0 Grad): Speichen hinter dem Rotorzahnrad
UEBERHANG_TELLER = 1.2       # tan(50,2 Grad): Unterseite des grossen Zahnradtellers
UEBERHANG_FRONT  = 1.15      # tan(49,0 Grad): Turmfront ueber dem Fluegelkreis
Z_FREI_FLUEGEL   = 6.0       # ueber den Fluegeln bleibt bis hier alles frei
R_FREI_FLUEGEL   = 63.5
SEG              = 160

# --------------------------------------------------------------- Helfer ---
def rev(profil, seg=SEG):
    """Rotationskoerper aus (r, z)-Polygon um die z-Achse."""
    return CrossSection([profil]).revolve(seg) if hasattr(CrossSection, "revolve") \
        else Manifold.revolve(CrossSection([profil]), seg)

def pos(p):
    """Polygon gegen den Uhrzeigersinn orientieren."""
    a = np.asarray(p, float)
    f = np.sum(a[:, 0]*np.roll(a[:, 1], -1) - np.roll(a[:, 0], -1)*a[:, 1])
    return a if f > 0 else a[::-1]

def rot_poly(p): return rev(pos(p))
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1-x0, y1-y0, z1-z0)).translate((x0, y0, z0))
def prisma_z(p, z0, z1):
    return Manifold.extrude(CrossSection([pos(p)]), z1-z0).translate((0, 0, z0))
def prisma_x(yz, x0, x1):
    """Polygon in (y, z), entlang x extrudiert."""
    m = Manifold.extrude(CrossSection([pos(yz)]), x1-x0)          # (y, z, x)
    return m.transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))
def zyl(r, z0, z1, seg=SEG): return Manifold.cylinder(z1-z0, r, r, seg).translate((0, 0, z0))
def summe(teile): return Manifold.batch_boolean(teile, OpType.Add)

# ---------------------------------------------------------- Verzahnung ---
def zahnrad_kontur(z):
    """Evolventenprofil; ein Zahn liegt mittig auf +x."""
    al = math.radians(EINGRIFFSWINKEL)
    r = MODUL*z/2; rb = r*math.cos(al)
    ra = r + KOPF_FAKTOR*MODUL; rf = r - FUSS_FAKTOR*MODUL
    inv = lambda a: math.tan(a) - a
    s = math.pi*MODUL/2 - FLANKENSPIEL/2                 # Zahndicke am Teilkreis
    halb = lambda q: s/(2*r) + inv(al) - inv(math.acos(min(1, rb/q)))
    radien = np.linspace(max(rb, rf), ra, 14)
    flanke = [(q, halb(q)) for q in radien]
    if rf < rb: flanke = [(rf, halb(rb))] + flanke
    pts = []
    for k in range(z):
        m = 2*math.pi*k/z
        for q, h in flanke:       pts.append((q*math.cos(m-h), q*math.sin(m-h)))
        for q, h in flanke[::-1]: pts.append((q*math.cos(m+h), q*math.sin(m+h)))
    return pts

def zahnkranz(z, steigung):
    """Zahnkranz mit unten angeschraegten Zaehnen (stuetzfrei)."""
    ra = MODUL*z/2 + KOPF_FAKTOR*MODUL
    rf = MODUL*z/2 - FUSS_FAKTOR*MODUL
    zu = Z_ZAHN_VOLL - (ra - rf)/steigung
    g = prisma_z(zahnrad_kontur(z), zu, Z_ZAHN_OBEN)
    huelle = rot_poly([(0, zu), (rf, zu), (ra+.05, Z_ZAHN_VOLL),
                       (ra+.05, Z_ZAHN_OBEN-.6), (ra-.55, Z_ZAHN_OBEN), (0, Z_ZAHN_OBEN)])
    return g ^ huelle, rf, zu

# --------------------------------------------------------------- Rotor ---
Z_KEGEL_H = Z_ZAHN_OBEN - 6.0        # Beginn des hinteren 45-Grad-Zapfenkegels
def r_zapfen(z):
    v = 1.0 + (R_ZAPFEN_BUND - R_ZAPFEN)
    if z <= 1.0: return R_ZAPFEN_BUND
    if z <= v:   return R_ZAPFEN_BUND - (z-1.0)
    if z <= Z_KEGEL_H: return R_ZAPFEN
    return R_ZAPFEN + (z-Z_KEGEL_H)

def rotor():
    kranz, rf, zu = zahnkranz(Z_ROTOR, 1.2)
    z_hals = zu - (rf - R_ROTORHALS)/1.2
    koerper = rot_poly([(0, 0), (R_NABE-.4, 0), (R_NABE, .4), (R_NABE, 5), (R_ROTORHALS, 8),
                        (R_ROTORHALS, z_hals), (rf, zu), (rf, Z_ZAHN_OBEN), (0, Z_ZAHN_OBEN)])
    teile = [koerper, kranz]
    for i in range(4):
        teile.append(fluegel(marke=(i == 0)).rotate((0, 0, WINKEL_FLUEGEL + 90*i)))
    g, k = SPIEL_RADIAL, SPIEL_KEGEL
    v = 1.0 + (R_ZAPFEN_BUND - R_ZAPFEN)
    rl, rr = R_ZAPFEN+g, R_ZAPFEN+1.3               # Lagerbohrung, Freistellung
    bohrung = rot_poly([
        (0, -1), (R_ZAPFEN_BUND+1.4, -1), (R_ZAPFEN_BUND+1.4, 0), (R_ZAPFEN_BUND+k, .8),
        (R_ZAPFEN_BUND+k, 1.0), (rl, v+k-g), (rl, 12), (rr, 13), (rr, 33), (rl, 34),
        (rl, Z_KEGEL_H-k+g), (r_zapfen(Z_ZAHN_OBEN+1)+k, Z_ZAHN_OBEN+1), (0, Z_ZAHN_OBEN+1)])
    return (summe(teile) - bohrung).translate((0, Y_ROTOR, 0))

def fluegel(marke):
    """Ein Fluegel entlang +x: Holm, Segelgitter und breites Spitzenfeld."""
    x0, x1, y0, y1, xs = 21.0, 57.2, -7.5, 14.0, 48.0
    t = [box(11, x1, -2.5, 2.5, 0, D_RUTE)]
    for y in (y0, 8.0-B_STAB/2, y1-B_STAB): t.append(box(x0, x1, y, y+B_STAB, 0, D_SEGEL))
    for x in np.linspace(x0, xs, 5): t.append(box(x, x+B_STAB, y0, y1, 0, D_SEGEL))
    t.append(box(xs, x1, y0, y1, 0, D_SEGEL))
    f = summe(t)
    if marke: f -= zyl(D_MARKE/2, -1, 9, 48).translate((52.6, 7.5, 0))
    return f ^ zyl(R_FLUEGEL, -1, 9, 360)

# -------------------------------------------------------------- Kurbel ---
Z_BUND = TIEFE - 12.7                                     # Oberkante zylindrischer Bund
def schale(r): return 12.3 + (r-6.5)/UEBERHANG_TELLER     # Unterseite des Zahnradtellers

def kurbel():
    kranz, rf, zu = zahnkranz(Z_KURBEL, UEBERHANG_TELLER)
    ri = 33.5                                       # Innenradius des Zahnkranzes
    kranz -= zyl(ri + 1, 0, TIEFE)
    zb = Z_BUND; h = R_BUND - R_WELLE
    welle = rot_poly([(0, 0), (R_FUSS-.4, 0), (R_FUSS, .4), (R_FUSS, 1), (R_WELLE, 1+R_FUSS-R_WELLE),
                      (R_WELLE, schale(R_WELLE)), (rf, zu), (rf, Z_ZAHN_OBEN), (ri, Z_ZAHN_OBEN),
                      (ri, schale(ri)+5), (R_WELLE+2.5, schale(R_WELLE)+7), (R_WELLE, schale(R_WELLE)+11),
                      (R_WELLE, zb-.8-h), (R_BUND, zb-.8), (R_BUND, zb), (R_WELLE, zb+h),
                      (R_WELLE, TIEFE-.4), (R_WELLE+3, TIEFE+2.6), (R_WELLE+3, TIEFE+8),
                      (R_WELLE+1.5, TIEFE+9.5), (0, TIEFE+9.5)])
    za = TIEFE + 2.2
    ze = za + (R_GRIFFKREIS + 6.2 - 7.5)/UEBERHANG + .3
    arm = Manifold.hull(zyl(7.5, za, za+7, 64) + zyl(6.2, ze, ze+5.5, 64).translate((R_GRIFFKREIS, 0, 0)))
    q = ze + 5
    griff = rev(pos([(0, q), (R_GRIFF+.4, q), (R_GRIFF-.5, q+6), (R_GRIFF+.5, q+L_GRIFF-7),
                     (R_GRIFF+.5, q+L_GRIFF-2), (R_GRIFF-1.5, q+L_GRIFF), (0, q+L_GRIFF)]), 72
                ).translate((R_GRIFFKREIS, 0, 0))
    halb = 360/Z_KURBEL/2                           # Zahnluecke zeigt auf den Rotor
    n = round((90/ (360/Z_KURBEL) - .5))            # ganze Teilungen bis +y
    phase = 90 - halb - n*360/Z_KURBEL
    return (summe([welle, kranz.rotate((0, 0, phase)), (arm+griff).rotate((0, 0, WINKEL_KURBEL))])
            ).translate((0, Y_KURBEL, 0))

def kurbel_freiraum():
    """Rotationssymmetrischer Raum, der im Gehaeuse fuer die Kurbel frei bleibt."""
    g, k, s = SPIEL_RADIAL, SPIEL_KEGEL, SPIEL_FREI
    ra = MODUL*Z_KURBEL/2 + KOPF_FAKTOR*MODUL + s
    rl = R_WELLE+g; h = R_BUND-R_WELLE; zb = Z_BUND
    zt = Z_ZAHN_OBEN + s
    return rot_poly([(0, -1), (R_FUSS+1.3, -1), (R_FUSS+1.3, 0), (R_FUSS+k, .8), (R_FUSS+k, 1.0),
                     (rl, 1+R_FUSS-R_WELLE+k-g), (rl, schale(rl)-s), (ra, schale(ra)-s), (ra, zt),
                     (R_BUND+2.5, zt), (R_BUND+k, zb-3), (R_BUND+k, zb), (rl, zb+h+k-g), (rl, TIEFE-1),
                     (rl+1.6, TIEFE+.6), (rl+1.6, TIEFE+2), (0, TIEFE+2)]).translate((0, Y_KURBEL, 0))

# ------------------------------------------------------------ Gehaeuse ---
def w_turm(y): return W_SOCKEL if y < 44.5 else W_48 - TAPER*(y-48)

def fase_vorn(y):
    """Eckschraege laeuft oberhalb des Sockels aus: dort neigt sich die Front schon um 49 Grad."""
    v = float(np.interp(y, [44.5, 58], [FASE_VORN, 1.5]))
    return v, v*FASE_VORN_Z/FASE_VORN

def schnitt_aussen(y, w):
    (v, vz), h = fase_vorn(y), FASE_HINTEN
    return [(sx*x, y, z) for sx in (-1, 1) for x, z in
            ((w-v, 0), (w, vz), (w, TIEFE-h), (w-h, TIEFE))]
def schnitt_innen(y, w):
    t, (v, vz), h, z1 = WAND, fase_vorn(y), FASE_HINTEN, TIEFE+3
    e = t*math.hypot(v, vz)/vz                       # Wanddicke t senkrecht zur Schraege
    return [(sx*x, y, z) for sx in (-1, 1) for x, z in
            ((w-v-e, 0), (w-t, vz*(1+(e-t)/v)), (w-t, TIEFE-h-.414*t), (w-h-1.414*t-3, z1))]
def loft(f, stufen):
    return summe([Manifold.hull_points(np.array(f(a, wa) + f(b, wb), float))
                  for (a, wa), (b, wb) in zip(stufen[:-1], stufen[1:])])

HAUBE = [(37.6, 99), (37.6, 106), (36.2, 118), (31.5, 135), (22.5, 146), (10, 154), (0, 157.5)]
def haube_poly(): return HAUBE + [(-x, y) for x, y in HAUBE[-2::-1]]

def ueber_ebene(dz):
    """Halbraum ueber der 49-Grad-Stirnschraege (stuetzfreie Turmfront)."""
    f = lambda y: (y-66.0)/UEBERHANG_FRONT + dz
    return prisma_x([(-5, -50), (-5, 300), (175, 300), (175, f(175)), (-5, f(-5))], -70, 70)
def fluegel_kegel(dz, dr=0.0):
    """Freiraum ueber dem Flugkreis, laeuft nach oben kegelfoermig zu."""
    r, z = R_FREI_FLUEGEL+dr, Z_FREI_FLUEGEL+dz-dr/UEBERHANG_FRONT
    return rev(pos([(0, -9), (r, -9), (r, z), (0, z+r/UEBERHANG_FRONT)]), 240).translate((0, Y_ROTOR, 0))

def gehaeuse():
    s = SPIEL_FREI
    stufen = [(0, W_SOCKEL), (44.5, W_SOCKEL), (58, w_turm(58)), (120, w_turm(120))]
    aussen = [loft(schnitt_aussen, stufen),
              prisma_z(haube_poly(), 0, TIEFE)]
    # Gesims unter der Haube, Sockelleiste und Galerie mit Bruestung
    aussen.append(loft(schnitt_aussen, [(97, w_turm(97)), (100, 41.2), (103, 41.2), (106, 37.0)]))
    aussen.append(loft(schnitt_aussen, [(0, 51.5), (5, 51.5), (7.5, 49)]))
    aussen.append(loft(schnitt_aussen, [(59, 46.6), (64, 51.6), (71, 51.6)])
                  - loft(schnitt_aussen, [(66, 49.8), (72, 49.8)]))
    aussen = summe(aussen)
    innen = loft(schnitt_innen, [(BODEN, W_SOCKEL), (44.5, W_SOCKEL), (58, w_turm(58)), (120, w_turm(120))])
    hin = CrossSection([pos(haube_poly())]).offset(-WAND, JoinType.Miter)
    innen += Manifold.extrude(hin, TIEFE+9) ^ box(-60, 60, 104, 170, -1, 200)
    innen = (innen ^ box(-70, 70, -5, 200, FRONT, 200) ^ ueber_ebene(4.0)) - fluegel_kegel(4.0, 3.0)
    schale_ = ((aussen ^ ueber_ebene(0)) - fluegel_kegel(0)) - innen

    # vorderes Kurbellager
    schale_ += zyl(R_WELLE+4.2, 0, 14, 96).translate((0, Y_KURBEL, 0)) - fluegel_kegel(0)

    # hintere Lagerbruecke: zwei 52-Grad-Kragarme aus den Seitenwaenden
    zu = Z_ZAHN_OBEN + s
    f = lambda x: zu + (46-abs(x))/UEBERHANG
    arm = Manifold.hull_points(np.array([(x, y, z) for y in (Y_KURBEL-14, Y_KURBEL+14)
            for x, z in ((0, f(0)), (49, f(46)-2.3), (49, f(46)+11), (12, TIEFE), (0, TIEFE))], float))
    arme = (arm + arm.mirror((1, 0, 0))) ^ loft(schnitt_aussen, stufen)
    schale_ += arme

    # fester Rotorzapfen und Speichen hinter dem Rotorzahnrad
    zo = Z_ZAHN_OBEN
    zk = zo + s; rk = r_zapfen(zk); zs = zk + 13.2    # Unter-/Oberkante der Speichen
    v = 1.0 + (R_ZAPFEN_BUND-R_ZAPFEN)
    zapfen = rot_poly([(0, 0), (R_ZAPFEN_BUND-.5, 0), (R_ZAPFEN_BUND, .5), (R_ZAPFEN_BUND, 1), (R_ZAPFEN, v),
                       (R_ZAPFEN, Z_KEGEL_H), (rk, zk), (rk, zs), (0, zs)]).translate((0, Y_ROTOR, 0))
    kegel = rot_poly([(0, zk), (rk, zk), (rk+45*UEBERHANG_SPEICHE, zk+45), (0, zk+45)]).translate((0, Y_ROTOR, 0))
    wi = 32.0
    zelt = summe([Manifold.hull_points(np.array([(sx*x, y, z) for y in (60, 170) for x, z in
                  ((wi, zk), (60, zk), (60, 140), (wi-90, zk+90/UEBERHANG_SPEICHE))], float)) for sx in (-1, 1)])
    traeger = kegel + zelt
    huelle = (loft(schnitt_aussen, stufen) + prisma_z(haube_poly(), 0, TIEFE)) ^ ueber_ebene(0)
    quer = box(-45, 45, Y_ROTOR-10, Y_ROTOR+10, zk, zs) ^ traeger ^ huelle
    hoch = box(-8, 8, Y_ROTOR, 170, zk, zs+7) ^ kegel ^ huelle

    # Auflagerkonsolen der Querspeichen an den Seitenwaenden
    kon = summe([Manifold.hull_points(np.array([(sx*x, y, z) for y in (Y_ROTOR-10, Y_ROTOR+10) for x, z in
                 ((36, zk-4), (wi, zk-.3), (wi, zs), (36, zs))], float)) for sx in (-1, 1)]) ^ huelle

    # Freiraum des Rotors; oberhalb der Zahnraeder nur, was nicht getragen waere
    rotor_frei = rot_poly([(0, -2), (33, -2), (33, Z_ZAHN_VOLL-4.4), (31.8, Z_ZAHN_VOLL-2.4), (31.8, zk), (0, zk)]).translate((0, Y_ROTOR, 0))
    luft = box(-31.9, 31.9, 86, 170, zk, zk+30) - traeger
    g = schale_ - rotor_frei - luft
    g = summe([g, quer, hoch, kon]) - kurbel_freiraum()
    g += zapfen

    # Fenster in den Seitenwaenden: Spitzbogen zeigt in Druckrichtung
    fen = prisma_x([(80, 56), (89, 56), (89, 68), (84.5, 73), (80, 68)], -70, 70)
    fen2 = prisma_x([(14, 40), (26, 40), (26, 56), (20, 62.5), (14, 56)], -70, 70)
    g -= fen + fen2
    # Vorderseite: Fenster mit Kreuz, Tuer als Spaltkontur (ohne Bruecken)
    for sx in (-1, 1):
        f0 = box(-6, 6, 14, 30, -1, FRONT+1) - box(-.9, .9, 13, 31, -2, 9) - box(-7, 7, 21.1, 22.9, -2, 9)
        g -= f0.translate((sx*24, 0, 0))
    bogen = lambda d: CrossSection([pos([(-9-d, 4-d), (9+d, 4-d), (9+d, 24)] +
              [((9+d)*math.cos(a), 24+(9+d)*math.sin(a)) for a in np.linspace(0, math.pi, 25)[1:-1]] +
              [(-9-d, 24)])])
    fuge = Manifold.extrude(bogen(0) - bogen(-1.2), 9).translate((0, 0, -1))      # durchgehender Tuerspalt ...
    stege = [box(-12, 12, y-1, y+1, -2, 9) for y in (8, 21)] + [box(-1.2, 1.2, 0, 40, -2, 9)]
    fuge -= summe(stege)                                                          # ... mit festen Stegen
    fuge += zyl(1.0, -2, 9, 24).translate((5.5, 15, 0))                           # Tuerknauf
    g -= fuge
    return g

# -------------------------------------------------------------- Export ---
def baue():
    return {"Gehaeuse": gehaeuse(), "Rotor": rotor(), "Kurbel": kurbel()}

def schreibe_stl(koerper, pfad):
    dreiecke = []
    for m in koerper:
        me = m.to_mesh()
        dreiecke.append(np.asarray(me.vert_properties)[:, :3][np.asarray(me.tri_verts)])
    t = np.concatenate(dreiecke).astype(np.float32)
    n = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    d = np.zeros(len(t), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    d["n"], d["v"] = n, t
    with open(pfad, "wb") as f:
        f.write(b"Windmuehle print-in-place, mm".ljust(80, b" "))
        f.write(struct.pack("<I", len(t))); f.write(d.tobytes())

if __name__ == "__main__":
    ziel = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(ziel, exist_ok=True)
    k = baue()
    for name, m in k.items():
        b = m.bounding_box()
        print(f"{name:9s} Status {m.status()}  Teile {len(m.decompose())}  Volumen {m.volume()/1000:.1f} cm3  "
              f"x {b[0]:.1f}..{b[3]:.1f}  y {b[1]:.1f}..{b[4]:.1f}  z {b[2]:.2f}..{b[5]:.1f}")
    schreibe_stl(k.values(), os.path.join(ziel, "Windmuehle.stl"))
    print(f"Uebersetzung {Z_KURBEL}/{Z_ROTOR} = {Z_KURBEL/Z_ROTOR}  Achsabstand {ACHSABSTAND} mm")
