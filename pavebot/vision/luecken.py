"""
Luecken-Finder: wo kommt der naechste Pflasterstein hin?

Idee: Sand und verlegtes Pflaster sind zwei parallele Ebenen (~8 cm Abstand).
Wir bauen eine Draufsicht-Karte (1 cm Raster) mit: Sand / Pflaster / Hindernis.
Dann suchen wir steingrosse Rechtecke im Sand, die an GENAU ZWEI angrenzenden
Seiten (eine lange + eine kurze = L-Ecke) am Pflaster anliegen.
"""
import cv2
import numpy as np

RASTER = 0.01          # m pro Kartenzelle
FUGE = 0.004           # m Fugenbreite, wird zur Steingroesse addiert
EBENE_TOL = 0.015      # m RANSAC-Toleranz
LAGE_MIN, LAGE_MAX = 0.06, 0.13   # m erlaubter Hoehenunterschied Sand <-> Pflaster
SAND_FREI = 0.90       # so viel der Luecke muss freier Sand sein
KONTAKT = 0.60         # so viel einer Seite muss an Pflaster grenzen


def _ransac(P, rng, tol, it=500, m=8000):
    if len(P) > m:
        P = P[rng.choice(len(P), m, replace=False)]
    best, bc = None, 0
    for _ in range(it):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        l = np.linalg.norm(n)
        if l < 1e-9:
            continue
        n /= l
        k = int((np.abs((P - a) @ n) < tol).sum())
        if k > bc:
            bc, best = k, (a, n)
    return best


def _verfeinern(P, a, n, tol):
    for _ in range(3):
        inl = P[np.abs((P - a) @ n) < tol]
        if len(inl) < 50:
            break
        a = inl.mean(0)
        n = np.linalg.svd(inl - a, full_matrices=False)[2][2]
    if np.dot(-a, n) < 0:      # Normale zeigt zur Kamera
        n = -n
    return a, n


def finde_ebenen(P, rng, anzahl=4):
    """Bis zu 4 dominante Ebenen nacheinander."""
    ebenen, rest = [], P
    for _ in range(anzahl):
        if len(rest) < 800:
            break
        r = _ransac(rest, rng, EBENE_TOL)
        if r is None:
            break
        a, n = _verfeinern(rest, *r, EBENE_TOL)
        drin = np.abs((rest - a) @ n) < 2 * EBENE_TOL
        ebenen.append((a, n, int(drin.sum())))
        rest = rest[~drin]
    return ebenen


def sand_und_pflaster(P, rng):
    """Sucht das Ebenen-Paar (parallel, 4-14 cm Abstand) mit der meisten Stuetzung.
    Gibt (sand_punkt, normale, pflaster_hoehe) zurueck."""
    eb = finde_ebenen(P, rng)
    best = None
    for i in range(len(eb)):
        for j in range(len(eb)):
            if i == j:
                continue
            ai, ni, ci = eb[i]
            aj, nj, cj = eb[j]
            if abs(np.dot(ni, nj)) < np.cos(np.radians(8)):
                continue
            d = float(np.dot(aj - ai, ni))   # >0: j liegt hoeher (naeher zur Kamera)
            if LAGE_MIN <= d <= LAGE_MAX:
                score = ci + cj
                if best is None or score > best[0]:
                    best = (score, ai, ni, d)
    if best is None:
        return None
    return best[1], best[2], best[3]


def _achsen(a, n):
    u = a - np.dot(a, n) * n
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def finde_luecken(xyz, gueltig, stein_l, stein_b, rng=None, max_luecken=5):
    rng = rng or np.random.default_rng(1)
    g = gueltig & np.isfinite(xyz).all(-1) & (np.linalg.norm(xyz, axis=-1) > 0.05)
    P = xyz[g]
    if len(P) < 2000:
        return [], None
    r = sand_und_pflaster(P, rng)
    if r is None:
        return [], {"fehler": "Sand + Pflaster nicht gefunden"}
    sand_a, n, d_pfl = r
    u, v = _achsen(sand_a, n)

    q = xyz - sand_a
    hoehe = np.where(g, q @ n, np.nan)
    pu, pv = q @ u, q @ v

    # Klassen pro Pixel: 1 Sand, 2 Pflaster, 3 Hindernis
    klasse = np.zeros(xyz.shape[:2], np.uint8)
    klasse[g & (np.abs(hoehe) < 0.03)] = 1
    klasse[g & (np.abs(hoehe - d_pfl) < 0.03)] = 2
    klasse[g & (klasse == 0)] = 3

    # Draufsicht-Karte
    u0, v0 = np.nanmin(pu[g]), np.nanmin(pv[g])
    W = int((np.nanmax(pu[g]) - u0) / RASTER) + 2
    H = int((np.nanmax(pv[g]) - v0) / RASTER) + 2
    W, H = min(W, 600), min(H, 600)
    ix = np.clip(((pu - u0) / RASTER).astype(int), 0, W - 1)
    iy = np.clip(((pv - v0) / RASTER).astype(int), 0, H - 1)
    stimmen = np.zeros((4, H, W), np.int32)
    for k in (1, 2, 3):
        m = g & (klasse == k)
        np.add.at(stimmen[k], (iy[m], ix[m]), 1)
    karte = np.argmax(stimmen, axis=0).astype(np.uint8)
    karte[stimmen[1:].sum(0) == 0] = 0                    # 0 = unbekannt
    # kleine Loecher in der Karte schliessen (weit entfernte Pixel sind duenn)
    for k in (1, 2):
        mk = (karte == k).astype(np.uint8)
        zu = cv2.morphologyEx(mk, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        karte[(karte == 0) & (zu > 0)] = k

    # Nur die grosse zusammenhaengende Pflasterflaeche zaehlt (nicht Gullideckel)
    pfl = (karte == 2).astype(np.uint8)
    nlab, lab, st, _ = cv2.connectedComponentsWithStats(pfl, connectivity=8)
    if nlab <= 1:
        return [], {"fehler": "kein Pflaster im Bild"}
    groesste = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    haupt = lab == groesste
    karte[(karte == 2) & ~haupt] = 3

    # Ausrichtung des Pflasters aus den Kanten (mod 90 Grad)
    m = cv2.GaussianBlur(haupt.astype(np.float32), (0, 0), 1.0)
    gx, gy = cv2.Sobel(m, cv2.CV_32F, 1, 0), cv2.Sobel(m, cv2.CV_32F, 0, 1)
    mag = np.hypot(gx, gy)
    ang = (np.degrees(np.arctan2(gy, gx)) % 90)
    hist, _ = np.histogram(ang, bins=90, range=(0, 90), weights=mag)
    hist = np.convolve(np.r_[hist[-2:], hist, hist[:2]], np.ones(5) / 5, "valid")
    theta = float(np.argmax(hist)) + 0.5

    # Karte so drehen, dass die Steinkanten achsparallel sind
    M = cv2.getRotationMatrix2D((W / 2, H / 2), theta, 1.0)
    kr = cv2.warpAffine(karte, M, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
    sand = (kr == 1).astype(np.float32)
    pfl = (kr == 2).astype(np.float32)
    S, PF = cv2.integral(sand), cv2.integral(pfl)

    def summe(I, x0, y0, x1, y1):
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, W), min(y1, H)
        if x1 <= x0 or y1 <= y0:
            return 0.0, 1
        return float(I[y1, x1] - I[y0, x1] - I[y1, x0] + I[y0, x0]), (x1 - x0) * (y1 - y0)

    Lc = int(round((stein_l + FUGE) / RASTER))
    Bc = int(round((stein_b + FUGE) / RASTER))
    s = 2  # Breite des Kontrollstreifens (Zellen)
    kandidaten = []
    for (w, h) in ((Lc, Bc), (Bc, Lc)):
        for y in range(1, H - h - 1):
            for x in range(1, W - w - 1):
                fs, A = summe(S, x, y, x + w, y + h)
                if fs < SAND_FREI * w * h:
                    continue
                seiten = {}
                for name, (a0, b0, a1, b1) in {
                        "oben": (x, y - s, x + w, y), "unten": (x, y + h, x + w, y + h + s),
                        "links": (x - s, y, x, y + h), "rechts": (x + w, y, x + w + s, y + h)}.items():
                    p, A2 = summe(PF, a0, b0, a1, b1)
                    seiten[name] = p / (abs(a1 - a0) * abs(b1 - b0))
                anl = [k for k, val in seiten.items() if val >= KONTAKT]
                if len(anl) != 2:
                    continue
                if set(anl) in ({"oben", "unten"}, {"links", "rechts"}):
                    continue          # gegenueberliegend = Schlitz, keine L-Ecke
                score = sum(seiten[k] for k in anl)
                kandidaten.append((score, x, y, w, h, tuple(anl)))

    # Nicht-Maximum-Unterdrueckung
    kandidaten.sort(key=lambda k: -k[0])
    gewaehlt = []
    for k in kandidaten:
        _, x, y, w, h, _ = k
        if all(abs(x + w / 2 - (g2[1] + g2[3] / 2)) > g2[3] / 2 + w / 2 - 2 or
               abs(y + h / 2 - (g2[2] + g2[4] / 2)) > g2[4] / 2 + h / 2 - 2 for g2 in gewaehlt):
            gewaehlt.append(k)
        if len(gewaehlt) >= max_luecken:
            break

    # Zurueck in 3D (Kamera-Koordinaten)
    Minv = cv2.invertAffineTransform(M)
    def zu3d(px, py, z):
        X, Y = Minv @ np.array([px, py, 1.0])
        return sand_a + (u0 + X * RASTER) * u + (v0 + Y * RASTER) * v + z * n

    richtung = {"oben": (0, -1), "unten": (0, 1), "links": (-1, 0), "rechts": (1, 0)}
    luecken = []
    for score, x, y, w, h, anl in gewaehlt:
        cx, cy = x + w / 2, y + h / 2
        mitte = zu3d(cx, cy, d_pfl)                     # Oberkante des fertigen Steins
        lang = (1, 0) if w > h else (0, 1)
        achse = zu3d(cx + lang[0], cy + lang[1], d_pfl) - mitte
        achse /= np.linalg.norm(achse)
        ex = sum(richtung[k][0] for k in anl); ey = sum(richtung[k][1] for k in anl)
        ecke = zu3d(cx + ex, cy + ey, d_pfl) - mitte     # Richtung in die Ecke
        ecke /= np.linalg.norm(ecke)
        ecken_px = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
        luecken.append({
            "ablagepunkt_m": [round(float(c), 4) for c in mitte],
            "einschub_richtung": [round(float(c), 3) for c in ecke],
            "liegt_an": list(anl),
            "kontakt": round(score / 2, 2),
            "_achse": achse,
            "_ecken_karte": [(Minv @ np.array([px, py, 1.0])) for px, py in ecken_px],
        })

    info = {"karte": karte, "u0": u0, "v0": v0, "ix": ix, "iy": iy, "g": g,
            "sand_a": sand_a, "n": n, "pflaster_hoehe": d_pfl, "theta": theta}
    return luecken, info


def zeichne_luecken(amp, luecken, info, skala=3):
    g = amp[np.isfinite(amp)]
    lo, hi = (np.percentile(g, 2), np.percentile(g, 98)) if g.size else (0, 1)
    bild = np.clip((amp - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
    bild = cv2.cvtColor(bild, cv2.COLOR_GRAY2BGR)
    if info and "karte" in info:
        k = info["karte"][info["iy"], info["ix"]]
        ov = bild.copy()
        ov[info["g"] & (k == 2)] = (255, 160, 0)     # Pflaster blau
        ov[info["g"] & (k == 1)] = (60, 60, 60)
        ov[info["g"] & (k == 3)] = (0, 0, 160)       # Hindernis rot
        bild = cv2.addWeighted(ov, 0.4, bild, 0.6, 0)
        for nr, l in enumerate(luecken):
            poly = np.array(l["_ecken_karte"], np.float32)
            m = np.zeros(info["karte"].shape, np.uint8)
            cv2.fillPoly(m, [np.round(poly).astype(np.int32)], 1)
            pix = info["g"] & (m[info["iy"], info["ix"]] > 0)
            farbe = (0, 255, 0) if nr == 0 else (0, 200, 255)
            bild[pix] = farbe
            ys, xs = np.nonzero(pix)
            if len(xs):
                cv2.putText(bild, str(nr), (int(xs.mean()) - 3, int(ys.mean()) + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    return cv2.resize(bild, None, fx=skala, fy=skala, interpolation=cv2.INTER_NEAREST)