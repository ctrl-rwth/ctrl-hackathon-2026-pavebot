"""
Stein-Erkennung mit ifm O3R (OVP810) - 3D-basiert, ohne Training.

Ablauf pro Bild:
  1. Punktwolke (XYZ) vom 3D-Port holen
  2. Boden als groesste Ebene finden (RANSAC)
  3. Alles, was ueber dem Boden liegt, als Objekt markieren
  4. Pro Objekt die Oberseite suchen -> Mittelpunkt, Groesse, Drehwinkel
  5. Mit den erwarteten Steinmassen vergleichen

Installation (einmalig):
  pip install ifm3dpy opencv-python numpy

Starten:
  python stein_erkennung.py                  # live von der Kamera
  python stein_erkennung.py --demo           # Testszene ohne Kamera
  python stein_erkennung.py --load aufnahme.npz

Tasten im Fenster:  q = beenden,  s = Bild speichern (.npz),
                    k = Kalibrierpunkt aufnehmen (siehe unten)
                    f = erkannte Fugen rot anzeigen (zum Einstellen)
                    l = umschalten GREIFEN (Steine finden) / LEGEN (freie Ecken)

LEGEN-Modus (--legen oder Taste l): sucht am Pflasterrand freie L-Ecken
(genau 2 Nachbarn). Gruen = beste Luecke. Ausgabe: ablagepunkt_m (Oberkante
des fertigen Steins), einschub_richtung (Richtung in die Ecke, zum Reinschieben).
Benoetigt die Datei luecken.py im selben Ordner!

Palette / dicht gepackte Steine: Steine werden an den Fugen (dunkle Linien
im Bild) getrennt. Kamera dafuer NAH ran (ca. 50-70 cm ueber den Steinen).
Sieht die Kamera keinen Boden mehr:  --ohne-boden

Haufen: Steine werden an Hoehenspruengen getrennt. Der HOECHSTE Stein steht
in der Ausgabe immer zuerst -> den greifen, neu fotografieren, wiederholen.

Kalibrierung (Kamera -> Roboter), gilt fuer EINE feste Fotoposition:
  1. Roboter in die Fotoposition fahren (die spaeter immer benutzt wird)
  2. Genau einen Stein ins Bild legen, Taste k druecken
  3. Roboter mit Saugduese auf die Mitte der Steinoberseite fahren,
     X Y Z (mm) vom FlexPendant im Terminal eintippen
  4. Roboter zurueck in die Fotoposition, Stein woanders hinlegen, wiederholen
  5. Ab 4 Punkten wird kalibrierung.json gespeichert -> ab dann gibt das
     Programm zusaetzlich "roboter_mm" und "drehung_roboter_grad" aus.
"""

import argparse
import json
import time

import cv2
import numpy as np

import luecken as lk

# ---------------------------------------------------------------------------
# Einstellungen - hier an eure Steine anpassen
# ---------------------------------------------------------------------------
STEIN_LAENGE = 0.205   # m  (von der Kamera gemessen, graue Steine)
STEIN_BREITE = 0.102   # m
STEIN_HOEHE = 0.088    # m  (nur zur Info, im Haufen wird die Hoehe nicht geprueft)
TOLERANZ = 0.025       # m  (alt, nicht mehr benutzt)

# Lockere Stein-Pruefung: alles, was ungefaehr Steingroesse hat und eckig ist
MIN_LAENGE, MAX_LAENGE = 0.12, 0.30   # m  (auch angeschnittene Steine am Bildrand)
MIN_BREITE, MAX_BREITE = 0.06, 0.16   # m
MIN_ECKIG = 0.70       # Flaeche / umschliessendes Rechteck. Stein ~0.9, Oval ~0.78,
                       # zerfranste Flecken < 0.7. Gullideckel ist ausserdem viel zu gross.

MIN_HOEHE = 0.02       # m  alles darunter gilt als Boden/Rauschen
MAX_HOEHE = 0.40       # m  alles darueber wird ignoriert (z.B. Stein am Greifer)
MIN_PIXEL = 40         # kleinere Flecken werden ignoriert
BODEN_TOLERANZ = 0.012 # m  Abstand, bis zu dem ein Punkt noch zum Boden zaehlt
KANTEN_SPRUNG = 0.012  # m  Hoehensprung zwischen Nachbarpixeln, ab dem eine Kante
                       #    angenommen wird -> trennt Steine im Haufen.
                       #    Kleiner = trennt staerker, groesser = weniger Zerstueckelung
MAX_NEIGUNG = 35       # Grad: steilere Flaechen (Seitenwaende) werden ignoriert

# Fugen-Erkennung (fuer dicht gepackte Steine gleicher Hoehe, z.B. Palette)
FUGEN_KONTRAST = 0.15  # Fuge = Pixel mind. 15 % dunkler als Umgebung.
                       #   Steine kleben zusammen -> kleiner (0.10)
                       #   Steine zerfallen in Stuecke -> groesser (0.25), 0 = aus
FUGEN_FENSTER = 4      # Pixel: Groesse der "Umgebung" fuer den Vergleich
FUGEN_VERBREITERN = 0  # Fugen um so viele Pixel verbreitern (1 = staerker trennen)


# ---------------------------------------------------------------------------
# Bildquellen
# ---------------------------------------------------------------------------
class KameraQuelle:
    """Holt Punktwolke + Amplitudenbild live vom OVP810."""

    def __init__(self, ip="192.168.0.69", port=None):
        from ifm3dpy.device import O3R
        from ifm3dpy.framegrabber import FrameGrabber, buffer_id

        self.bid = buffer_id
        self.o3r = O3R(ip)
        cfg = self.o3r.get()

        if port is None:  # 3D-Port automatisch suchen
            for name, p in cfg["ports"].items():
                typ = p.get("info", {}).get("features", {}).get("type", "")
                if typ == "3D":
                    port = name
                    break
        if port is None:
            raise RuntimeError("Kein 3D-Port gefunden. Mit --port port2 angeben.")
        print(f"Nutze 3D-Port: {port}")

        try:
            self.o3r.set({"ports": {port: {"state": "RUN"}}})
        except Exception as e:  # z.B. schon im RUN-Modus
            print("Hinweis beim Setzen auf RUN:", e)

        pcic = cfg["ports"][port]["data"]["pcicTCPPort"]
        self.fg = FrameGrabber(self.o3r, pcic)
        self.amp_id = getattr(buffer_id, "NORM_AMPLITUDE_IMAGE", None) or buffer_id.AMPLITUDE_IMAGE
        self.fg.start([buffer_id.XYZ, self.amp_id, buffer_id.CONFIDENCE_IMAGE])

    def hole_bild(self):
        ok, frame = self.fg.wait_for_frame().wait_for(1500)
        if not ok:
            return None
        xyz = np.asarray(frame.get_buffer(self.bid.XYZ), dtype=np.float32)
        amp = np.asarray(frame.get_buffer(self.amp_id), dtype=np.float32)
        conf = np.asarray(frame.get_buffer(self.bid.CONFIDENCE_IMAGE))
        gueltig = (conf & 1) == 0  # Bit 0 gesetzt = ungueltiges Pixel
        return xyz, amp, gueltig

    def stop(self):
        self.fg.stop()


class DateiQuelle:
    """Spielt eine gespeicherte .npz-Aufnahme ab (zum Testen ohne Kamera)."""

    def __init__(self, pfad):
        d = np.load(pfad)
        self.daten = (d["xyz"], d["amp"], d["gueltig"])

    def hole_bild(self):
        time.sleep(0.1)
        return self.daten

    def stop(self):
        pass


class DemoQuelle:
    """Erzeugt eine kuenstliche Szene: schraeg blickende Kamera, Boden, 2 Steine."""

    def __init__(self, hoehe=0.6, neigung_grad=40, b=224, h=172):
        self.b, self.h = b, h
        fov_h, fov_v = np.radians(60), np.radians(45)
        c, r = np.meshgrid(np.arange(b), np.arange(h))
        az = (c - b / 2) / b * fov_h
        el = -(r - h / 2) / h * fov_v
        d = np.stack([np.ones_like(az), np.tan(az), np.tan(el)], -1)
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
        t = np.radians(neigung_grad)
        rot = np.array([[np.cos(t), 0, np.sin(t)], [0, 1, 0], [-np.sin(t), 0, np.cos(t)]])
        self.d = d @ rot.T
        self.boden_z = -hoehe
        # (x, y, Drehwinkel) der Steine auf dem Boden
        self.steine = [(0.75, 0.05, 20), (0.55, -0.20, -50)]
        self.rng = np.random.default_rng(0)

    def hole_bild(self):
        time.sleep(0.1)
        d = self.d
        with np.errstate(divide="ignore", invalid="ignore"):
            t = self.boden_z / d[..., 2]
        xyz = d * t[..., None]
        gueltig = (d[..., 2] < -1e-3) & (t < 4.0)

        z_oben = self.boden_z + STEIN_HOEHE
        with np.errstate(divide="ignore", invalid="ignore"):
            t2 = z_oben / d[..., 2]
        p2 = d * t2[..., None]
        for sx, sy, yaw in self.steine:
            a = np.radians(yaw)
            lx = (p2[..., 0] - sx) * np.cos(a) + (p2[..., 1] - sy) * np.sin(a)
            ly = -(p2[..., 0] - sx) * np.sin(a) + (p2[..., 1] - sy) * np.cos(a)
            drin = (np.abs(lx) < STEIN_LAENGE / 2) & (np.abs(ly) < STEIN_BREITE / 2) & gueltig
            xyz[drin] = p2[drin]

        xyz = xyz + self.rng.normal(0, 0.003, xyz.shape)
        xyz[~gueltig] = 0
        amp = np.clip(1.0 / (np.linalg.norm(xyz, axis=-1) + 0.1), 0, 5)
        return xyz.astype(np.float32), amp.astype(np.float32), gueltig

    def stop(self):
        pass


# ---------------------------------------------------------------------------
# Erkennung
# ---------------------------------------------------------------------------
def finde_boden(punkte, rng, iterationen=300):
    """RANSAC: groesste Ebene = Boden. Gibt (Punkt, Normale) zurueck,
    Normale zeigt zur Kamera hin (also 'nach oben')."""
    if len(punkte) > 6000:
        punkte = punkte[rng.choice(len(punkte), 6000, replace=False)]
    beste, beste_anzahl = None, 0
    for _ in range(iterationen):
        a, b, c = punkte[rng.choice(len(punkte), 3, replace=False)]
        n = np.cross(b - a, c - a)
        laenge = np.linalg.norm(n)
        if laenge < 1e-9:
            continue
        n /= laenge
        anzahl = int((np.abs((punkte - a) @ n) < BODEN_TOLERANZ).sum())
        if anzahl > beste_anzahl:
            beste, beste_anzahl = (a, n), anzahl
    a, n = beste
    inlier = punkte[np.abs((punkte - a) @ n) < BODEN_TOLERANZ]
    mitte = inlier.mean(axis=0)
    _, _, vt = np.linalg.svd(inlier - mitte, full_matrices=False)
    n = vt[2]
    if np.dot(-mitte, n) < 0:  # Normale soll Richtung Kamera zeigen
        n = -n
    return mitte, n


def ebenen_achsen(mitte, n):
    """Zwei Achsen in der Bodenebene: u = 'von der Kamera weg', v = quer dazu."""
    u = mitte - np.dot(mitte, n) * n
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    return u, v


def finde_fugen(amp, gueltig):
    """Fugen zwischen dicht gepackten Steinen: im Amplitudenbild dunkler als
    die Umgebung. Gibt eine Maske der Fugen-Pixel zurueck."""
    a = np.where(gueltig, amp, 0).astype(np.float32)
    w = gueltig.astype(np.float32)
    s = FUGEN_FENSTER
    umgebung = cv2.GaussianBlur(a, (0, 0), s) / np.maximum(cv2.GaussianBlur(w, (0, 0), s), 1e-6)
    fuge = gueltig & (a < umgebung * (1.0 - FUGEN_KONTRAST))
    if FUGEN_VERBREITERN > 0:
        k = np.ones((2 * FUGEN_VERBREITERN + 1,) * 2, np.uint8)
        fuge = cv2.dilate(fuge.astype(np.uint8), k).astype(bool)
    return fuge


def erkenne_steine(xyz, gueltig, rng, amp=None, ohne_boden=False):
    gueltig = gueltig & np.isfinite(xyz).all(-1) & (np.linalg.norm(xyz, axis=-1) > 0.05)
    punkte = xyz[gueltig]
    if len(punkte) < 500:
        return [], None, None

    boden_p, n = finde_boden(punkte, rng)
    u, v = ebenen_achsen(boden_p, n)

    hoehe = np.full(xyz.shape[:2], np.nan, np.float32)
    hoehe[gueltig] = (xyz[gueltig] - boden_p) @ n
    hz = np.nan_to_num(hoehe, nan=-9.0)

    # Ist die groesste Ebene wirklich der Boden? Wenn ein merklicher Teil der
    # Punkte DARUNTER liegt, ist sie eher die oberste Steinlage (Kamera nah an
    # der Palette) -> diese Lage dann mit auswerten.
    unter = float(np.mean(hz[gueltig] < -0.03))
    if ohne_boden or unter > 0.03:
        maske = (hz > -BODEN_TOLERANZ) & (hz < MAX_HOEHE)
    else:
        maske = (hz > MIN_HOEHE) & (hz < MAX_HOEHE)

    # Fugen zwischen dicht liegenden Steinen herausschneiden
    fugen = None
    if amp is not None and FUGEN_KONTRAST > 0:
        fugen = finde_fugen(amp, gueltig)
        maske &= ~fugen

    # Kanten im Hoehenbild finden: Wo der Hoehenunterschied zum Nachbarpixel
    # gross ist, liegt eine Stein-Kante oder eine Seitenwand. Diese Pixel werden
    # entfernt -> uebrig bleiben die einzelnen Oberseiten, auch im Haufen.
    h0 = np.where(np.isfinite(hoehe), hoehe, -1.0).astype(np.float32)
    sprung = np.zeros_like(h0)
    for dy, dx in ((0, 1), (1, 0), (0, -1), (-1, 0)):
        sprung = np.maximum(sprung, np.abs(h0 - np.roll(np.roll(h0, dy, 0), dx, 1)))
    maske &= sprung < KANTEN_SPRUNG

    maske = cv2.morphologyEx(maske.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    anzahl, labels, stats, _ = cv2.connectedComponentsWithStats(maske, connectivity=4)

    funde = []
    for i in range(1, anzahl):
        if stats[i, cv2.CC_STAT_AREA] < MIN_PIXEL:
            continue
        komp = labels == i
        pts = xyz[komp]

        # Flaeche als Ebene fitten -> Normale = Neigung der Oberseite
        mitte = pts.mean(axis=0)
        _, _, vt = np.linalg.svd(pts - mitte, full_matrices=False)
        fl_n = vt[2] if np.dot(vt[2], n) > 0 else -vt[2]
        neigung = float(np.degrees(np.arccos(np.clip(np.dot(fl_n, n), -1, 1))))
        if neigung > MAX_NEIGUNG:
            continue  # Seitenwand o.ae.

        # Umriss in der Ebene der Flaeche messen (funktioniert auch bei schraegen Steinen)
        fu = u - np.dot(u, fl_n) * fl_n
        fu /= np.linalg.norm(fu)
        fv = np.cross(fl_n, fu)
        q = pts - mitte
        uv = np.stack([q @ fu, q @ fv], axis=1).astype(np.float32)

        (cu, cv_), (w, l), a = cv2.minAreaRect(uv)
        ecken = cv2.boxPoints(((cu, cv_), (w, l), a))
        kante1, kante2 = ecken[1] - ecken[0], ecken[2] - ecken[1]
        lang = kante1 if np.linalg.norm(kante1) >= np.linalg.norm(kante2) else kante2
        lang = lang / max(np.linalg.norm(lang), 1e-9)
        achse = lang[0] * fu + lang[1] * fv           # Laengsachse in 3D
        winkel = np.degrees(np.arctan2(lang[1], lang[0]))
        winkel = (winkel + 90) % 180 - 90   # auf -90..+90 Grad

        laenge, breite = max(w, l), min(w, l)
        # Wie rechteckig ist die Flaeche? (Pixelflaeche geschaetzt ueber Punktdichte)
        flaeche_rect = max(w * l, 1e-9)
        hull = cv2.convexHull(uv)
        eckig = float(cv2.contourArea(hull) / flaeche_rect)
        ys, xs = np.nonzero(komp)
        am_rand = bool(xs.min() <= 1 or ys.min() <= 1 or
                       xs.max() >= komp.shape[1] - 2 or ys.max() >= komp.shape[0] - 2)
        ist_stein = (MIN_LAENGE <= laenge <= MAX_LAENGE and
                     MIN_BREITE <= breite <= MAX_BREITE and
                     eckig >= MIN_ECKIG)
        # Flaeche passt fuer mehrere Steine nebeneinander?
        anzahl_geschaetzt = (laenge * breite) / (STEIN_LAENGE * STEIN_BREITE)
        if anzahl_geschaetzt > 8:
            continue  # riesige Flaeche (Boden, ganze Palette) -> kein Kandidat

        greifpunkt = mitte + cu * fu + cv_ * fv
        oben_h = float((greifpunkt - boden_p) @ n)
        funde.append({
            "stein": bool(ist_stein),
            "greifpunkt_m": [round(float(x), 4) for x in greifpunkt],
            "drehung_grad": round(float(winkel), 1),
            "neigung_grad": round(neigung, 1),
            "laenge_m": round(float(laenge), 3),
            "breite_m": round(float(breite), 3),
            "hoehe_m": round(oben_h, 3),
            "ca_steine": round(float(anzahl_geschaetzt), 1),
            "eckig": round(eckig, 2),
            "am_rand": am_rand,
            "pixel": int(stats[i, cv2.CC_STAT_AREA]),
            "_maske": komp,
            "_achse": achse,
            "_normale": fl_n,
        })

    # Steine zuerst, darunter der HOECHSTE zuerst (beim Haufen von oben abtragen)
    # Steine zuerst, ganz sichtbare vor angeschnittenen, dann der hoechste
    funde.sort(key=lambda f: (not f["stein"], f["am_rand"], -f["hoehe_m"]))
    return funde, hoehe, (boden_p, n, fugen)


# ---------------------------------------------------------------------------
# Anzeige
# ---------------------------------------------------------------------------
def zeichne(amp, funde, skala=3, fugen=None):
    g = amp[np.isfinite(amp)]
    lo, hi = (np.percentile(g, 2), np.percentile(g, 98)) if g.size else (0, 1)
    bild = np.clip((amp - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
    bild = cv2.cvtColor(bild, cv2.COLOR_GRAY2BGR)
    if fugen is not None:
        bild[fugen] = (0, 0, 255)   # erkannte Fugen rot
    bild = cv2.resize(bild, None, fx=skala, fy=skala, interpolation=cv2.INTER_NEAREST)

    for nr, f in enumerate(funde):
        farbe = (0, 200, 0) if f["stein"] else (0, 165, 255)
        m = cv2.resize(f["_maske"].astype(np.uint8), None, fx=skala, fy=skala,
                       interpolation=cv2.INTER_NEAREST)
        overlay = bild.copy()
        overlay[m > 0] = farbe
        bild = cv2.addWeighted(overlay, 0.35, bild, 0.65, 0)
        konturen, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(bild, konturen, -1, farbe, 2)
        ys, xs = np.nonzero(m)
        text = f"{nr}: {'Stein' if f['stein'] else '?'} {f['drehung_grad']:+.0f}deg"
        cv2.putText(bild, text, (int(xs.mean()) - 40, int(ys.mean())),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        cv2.putText(bild, text, (int(xs.mean()) - 40, int(ys.mean())),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, farbe, 1)
    return bild


# ---------------------------------------------------------------------------
# Kalibrierung Kamera -> Roboter
# ---------------------------------------------------------------------------
# Gilt NUR fuer die eine feste Fotoposition des Roboters! Immer von genau
# dieser Position aus fotografieren.
KALIB_PUNKTE = "kalib_punkte.json"   # gesammelte Punktpaare
KALIB_DATEI = "kalibrierung.json"    # berechnete Umrechnung


def berechne_kalibrierung(kam_m, rob_mm):
    """Starre Transformation (Drehung R + Verschiebung t) per SVD (Kabsch).
    Kamera-Punkte in m, Roboter-Punkte in mm. Ergebnis rechnet m -> mm."""
    A = np.asarray(kam_m, float) * 1000.0
    B = np.asarray(rob_mm, float)
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    t = cb - R @ ca
    fehler = np.linalg.norm(A @ R.T + t - B, axis=1)
    return R, t, fehler


def lade_json(pfad, standard):
    try:
        with open(pfad, encoding="utf-8") as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return standard


def punkt_aufnehmen(funde):
    """Taste k: Kamera-Punkt des obersten Steins + Roboter-Koordinaten eintippen."""
    steine = [f for f in funde if f["stein"]]
    if len(steine) != 1:
        print(f"\n>>> Fuer die Kalibrierung genau EINEN Stein ins Bild legen "
              f"(gerade erkannt: {len(steine)}).")
        return None
    kam = steine[0]["greifpunkt_m"]
    print(f"\n>>> Kamera-Punkt: {kam}")
    print(">>> Jetzt den Roboter mit dem FlexPendant so fahren, dass die Saugduese")
    print(">>> genau die MITTE der Steinoberseite beruehrt (richtiges Tool + wobj0!).")
    eingabe = input(">>> Roboter X Y Z in mm eintippen (z.B. 512.3 -120.4 85.0), leer = abbrechen: ")
    try:
        rob = [float(x) for x in eingabe.replace(",", " ").split()]
        assert len(rob) == 3
    except (ValueError, AssertionError):
        print(">>> Abgebrochen.")
        return None

    punkte = lade_json(KALIB_PUNKTE, [])
    punkte.append({"kamera_m": kam, "roboter_mm": rob})
    with open(KALIB_PUNKTE, "w", encoding="utf-8") as f:
        json.dump(punkte, f, indent=2)
    print(f">>> Punkt {len(punkte)} gespeichert.")

    if len(punkte) < 4:
        print(f">>> Noch mindestens {4 - len(punkte)} Punkt(e) an ANDEREN Stellen aufnehmen.")
        return None
    R, t, fehler = berechne_kalibrierung([p["kamera_m"] for p in punkte],
                                          [p["roboter_mm"] for p in punkte])
    for nr, e in enumerate(fehler, 1):
        print(f"    Punkt {nr}: Abweichung {e:.1f} mm")
    print(f">>> Mittlere Abweichung: {fehler.mean():.1f} mm "
          f"({'gut' if fehler.mean() < 10 else 'zu gross - Punkte pruefen'})")
    kalib = {"R": R.tolist(), "t": t.tolist(), "fehler_mm": float(fehler.mean())}
    with open(KALIB_DATEI, "w", encoding="utf-8") as f:
        json.dump(kalib, f, indent=2)
    print(f">>> Kalibrierung gespeichert in {KALIB_DATEI}")
    return kalib


def in_roboter(f, kalib):
    """Haengt Roboter-Koordinaten (mm) und Drehwinkel um Roboter-Z an."""
    R, t = np.array(kalib["R"]), np.array(kalib["t"])
    punkt = f.get("greifpunkt_m", f.get("ablagepunkt_m"))
    p = R @ (np.array(punkt) * 1000.0) + t
    if "einschub_richtung" in f:
        e = R @ np.array(f["einschub_richtung"])
        f["einschub_roboter"] = [round(float(x), 3) for x in e]
    achse = R @ f["_achse"]
    dreh = np.degrees(np.arctan2(achse[1], achse[0]))
    dreh = (dreh + 90) % 180 - 90
    f["roboter_mm"] = [round(float(x), 1) for x in p]
    f["drehung_roboter_grad"] = round(float(dreh), 1)


# ---------------------------------------------------------------------------
# Hauptprogramm
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Stein-Erkennung mit ifm O3R")
    ap.add_argument("--ip", default="192.168.0.69")
    ap.add_argument("--port", default=None, help="3D-Port, z.B. port2 (sonst automatisch)")
    ap.add_argument("--demo", action="store_true", help="kuenstliche Testszene ohne Kamera")
    ap.add_argument("--load", help=".npz-Aufnahme abspielen")
    ap.add_argument("--no-gui", action="store_true", help="ohne Fenster, nur Textausgabe")
    ap.add_argument("--einmal", action="store_true", help="nur ein Bild auswerten")
    ap.add_argument("--legen", action="store_true",
                    help="Ablage-Modus: freie L-Ecken am Pflasterrand suchen (Taste l)")
    ap.add_argument("--ohne-boden", action="store_true",
                    help="Kamera sieht nur die Steinlage, keinen Boden (nah an der Palette)")
    args = ap.parse_args()

    if args.demo:
        quelle = DemoQuelle()
    elif args.load:
        quelle = DateiQuelle(args.load)
    else:
        quelle = KameraQuelle(args.ip, args.port)

    rng = np.random.default_rng(1)
    kalib = lade_json(KALIB_DATEI, None)
    zeige_fugen = False
    legen = args.legen
    print("Kalibrierung geladen." if kalib else
          "Noch keine Kalibrierung - Positionen nur in Kamera-Koordinaten. (Taste k = kalibrieren)")
    try:
        while True:
            daten = quelle.hole_bild()
            if daten is None:
                print("Kein Bild bekommen (Timeout) - laeuft der Port auf RUN?")
                continue
            xyz, amp, gueltig = daten
            if legen:
                funde, linfo = lk.finde_luecken(xyz, gueltig, STEIN_LAENGE, STEIN_BREITE, rng)
                info, fugen = None, None
            else:
                funde, _, info = erkenne_steine(xyz, gueltig, rng, amp, args.ohne_boden)
                fugen = info[2] if (info and zeige_fugen) else None
            if kalib:
                for f in funde:
                    in_roboter(f, kalib)

            ausgabe = [{k: v for k, v in f.items() if not k.startswith("_")} for f in funde]
            print(json.dumps(ausgabe, ensure_ascii=False))

            if not args.no_gui:
                bild = (lk.zeichne_luecken(amp, funde, linfo) if legen
                        else zeichne(amp, funde, fugen=fugen))
                cv2.imshow("Stein-Erkennung (q=Ende s=speichern k=kalibrieren f=Fugen l=Legen)",
                           bild)
                taste = cv2.waitKey(1) & 0xFF
                if taste == ord("q"):
                    break
                if taste == ord("s"):
                    name = time.strftime("aufnahme_%H%M%S.npz")
                    np.savez_compressed(name, xyz=xyz, amp=amp, gueltig=gueltig)
                    print("Gespeichert:", name)
                if taste == ord("l"):
                    legen = not legen
                    print(">>> Modus:", "LEGEN (freie Ecken)" if legen else "GREIFEN (Steine)")
                if taste == ord("f"):
                    zeige_fugen = not zeige_fugen
                if taste == ord("k") and not legen:
                    neu = punkt_aufnehmen(funde)
                    if neu:
                        kalib = neu
            if args.einmal:
                if args.no_gui:
                    cv2.imwrite("stein_erkennung_vorschau.png",
                                lk.zeichne_luecken(amp, funde, linfo) if legen else
                                zeichne(amp, funde, fugen=info[2] if info else None))
                break
    finally:
        quelle.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()