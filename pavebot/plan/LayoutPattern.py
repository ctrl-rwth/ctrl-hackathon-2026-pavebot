import numpy as np
n = 25


b=20#brickkwidth 
h=10#brickhihgt
# Matrix erstellen: Rand = 0, Inneres = 1
A = [
    [
        0 if zeile in (0, n - 1) or spalte in (0, n - 1) else 1
        for spalte in range(n)
    ]
    for zeile in range(n)
]
#Otherwise insert Matrix A here, if you modelled it by our AI Tool 
 
 
X=np.zeros(int(n*(n/2)), dtype=int)
Y=np.zeros(int(n*(n/2)), dtype=int)
R=np.zeros(int(n*(n/2)), dtype=int)
X[2]=10
Y[2]=10
# Zwei benachbarte Startzellen, direkt innerhalb des unteren Randes
k = 2
A[n-2][n-2] = k
A[n-3][n-2] = k

for r in range(10):
    for e in range(r):
        A[10-r][e]=0

# Die nächste neu markierte Zelle bekommt zunächst den Wert 3.
naechster_wert = 3


def nachbarn(zeile, spalte):
    """Liefert die vier direkten Nachbarpositionen."""
    return [
        (zeile - 1, spalte),  # oben
        (zeile + 1, spalte),  # unten
        (zeile, spalte - 1),  # links
        (zeile, spalte + 1),  # rechts
    ]


def ist_kandidat(zeile, spalte):
    """
    Gibt die Anzahl markierter Nachbarn zurück, wenn die Zelle
    bearbeitet werden kann. Andernfalls gibt die Funktion 0 zurück.
    """
    wert = A[zeile][spalte]

    if wert in (0, 1):
        return 0

    werte = [
        A[nz][ns]
        for nz, ns in nachbarn(zeile, spalte)
        if 0 <= nz < n and 0 <= ns < n
    ]

    if not any(nachbarwert == 1 for nachbarwert in werte):
        return 0

    # bearbeite_zelle benötigt einen benachbarten Teil
    # desselben Steins, um einen ihrer Fälle auszuführen.
    if not any(nachbarwert == wert for nachbarwert in werte):
        return 0

    return sum(nachbarwert not in (0, 1) for nachbarwert in werte)









def bearbeite_zelle(zeile, spalte, neuer_wert):
    """
    Bearbeitet eine ausgewählte Zelle.
    Gibt True zurück, falls eine Zelle verändert wurde.
    """

    # ---------------------------------------------------------
    # Nachbar OBEN
    # ---------------------------------------------------------
    #oben_z = zeile - 1
    #oben_s = spalte
    if A[zeile+1][spalte] == A[zeile][spalte]:
        if A[zeile-1][spalte] == 1:

            if A[zeile-1][spalte+1] == 1:
                A[zeile-1][spalte+1] = neuer_wert
                A[zeile-1][spalte] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte+1))*h
                Y[neuer_wert]=((n-1)-(zeile-1))*h
                R[neuer_wert]=0
            else:
                A[zeile-1][spalte] = 0
                return False
        elif A[zeile][spalte-1] == 1:
            if A[zeile-1][spalte-1] == 1:
                A[zeile-1][spalte-1] = neuer_wert
                A[zeile][spalte-1] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte-1))*h
                Y[neuer_wert]=((n-1)-(zeile))*h
                R[neuer_wert]=0
            else:
                A[zeile][spalte-1] = 0
                return False
        elif A[zeile][spalte+1] == 1:
            if A[zeile][spalte+2] == 1:
                A[zeile][spalte+1] = neuer_wert
                A[zeile][spalte+2] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte+2))*h
                Y[neuer_wert]=((n-1)-(zeile))*h
                R[neuer_wert]=0
            else:
                A[zeile][spalte+1] = 0
                return False
        R[neuer_wert]=1
    
    
    elif A[zeile-1][spalte] == A[zeile][spalte]:
            
        if A[zeile+1][spalte] == 1:
            if A[zeile+1][spalte-1] == 1:
                A[zeile+1][spalte-1] = neuer_wert
                A[zeile+1][spalte] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte))*h
                Y[neuer_wert]=((n-1)-(zeile+1))*h
                R[neuer_wert]=0
            else:
                A[zeile+1][spalte] = 0
                return False
        elif A[zeile][spalte-1] == 1:
            if A[zeile][spalte-2] == 1:
                A[zeile][spalte-1] = neuer_wert
                A[zeile][spalte-2] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte-1))*h
                Y[neuer_wert]=((n-1)-(zeile))*h
                R[neuer_wert]=0
            else:
                A[zeile][spalte-1] = 0
                return False
        elif A[zeile][spalte+1] == 1:
            if A[zeile+1][spalte+1] == 1:
                A[zeile][spalte+1] = neuer_wert
                A[zeile+1][spalte+1] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte+1))*h
                Y[neuer_wert]=((n-1)-(zeile+1))*h
                R[neuer_wert]=0
            else:
                A[zeile][spalte+1] = 0
                return False
        R[neuer_wert]= 1
    
    elif A[zeile][spalte-1] == A[zeile][spalte]:
        if A[zeile+1][spalte] == 1:
            if A[zeile+1][spalte+1] == 1:
                A[zeile+1][spalte+1] = neuer_wert
                A[zeile+1][spalte] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte+1))*h
                Y[neuer_wert]=((n-1)-(zeile+1))*h
                R[neuer_wert]=1
            else:
                A[zeile+1][spalte] = 0
                return False
        elif A[zeile-1][spalte] == 1:
            if A[zeile-2][spalte] == 1:
                A[zeile-1][spalte] = neuer_wert
                A[zeile-2][spalte] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte))*h
                Y[neuer_wert]=((n-1)-(zeile-1))*h
                R[neuer_wert]=1
            else:
                A[zeile-1][spalte] = 0
                return False
        elif A[zeile][spalte+1] == 1:
            if A[zeile-1][spalte+1] == 1:
                A[zeile][spalte+1] = neuer_wert
                A[zeile-1][spalte+1] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte+1))*h
                Y[neuer_wert]=((n-1)-(zeile))*h
                R[neuer_wert]=1
            else:
                A[zeile][spalte+1] = 0
                return False
        R[neuer_wert]=0
    elif A[zeile][spalte+1] == A[zeile][spalte]:
        if A[zeile+1][spalte] == 1:
            if A[zeile+2][spalte] == 1:
                A[zeile+1][spalte] = neuer_wert
                A[zeile+2][spalte] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte))*h
                Y[neuer_wert]=((n-1)-(zeile+2))*h
                R[neuer_wert]=1
            else:
                A[zeile+1][spalte] = 0
                return False
                    
        elif A[zeile-1][spalte] == 1:
            if A[zeile-1][spalte-1] == 1:
                A[zeile-1][spalte] = neuer_wert
                A[zeile-1][spalte-1] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte))*h
                Y[neuer_wert]=((n-1)-(zeile-1))*h
                R[neuer_wert]=1
            else:
                A[zeile-1][spalte-1] = 0
                return False
        elif A[zeile][spalte-1] == 1:
            if A[zeile+1][spalte-1] == 1:
                A[zeile][spalte-1] = neuer_wert
                A[zeile+1][spalte-1] = neuer_wert
                X[neuer_wert]=((n-1)-(spalte-1))*h
                Y[neuer_wert]=((n-1)-(zeile+1))*h
                R[neuer_wert]=1
            else:
                A[zeile][spalte-1] = 0
                return False
        R[neuer_wert]=0
    
    
    return True
    # ---------------------------------------------------------
    # Nachbar UNTEN: eigene Regeln hier ergänzen
    # ---------------------------------------------------------
    # unten_z = zeile + 1
    # unten_s = spalte
    #
    # if A[unten_z][unten_s] == 1:
    #     ...
    #     return True

    # ---------------------------------------------------------
    # Nachbar LINKS: eigene Regeln hier ergänzen
    # ---------------------------------------------------------
    # links_z = zeile
    # links_s = spalte - 1
    #
    # if A[links_z][links_s] == 1:
    #     ...
    #     return True

    # ---------------------------------------------------------
    # Nachbar RECHTS: eigene Regeln hier ergänzen
    # ---------------------------------------------------------
    # rechts_z = zeile
    # rechts_s = spalte + 1
    #
    # if A[rechts_z][rechts_s] == 1:
    #     ...
    #     return True

    return False


# Eine Zelle wird nur einmal als Ausgangszelle bearbeitet.
# Sonst könnte dieselbe Zelle immer wieder ausgewählt werden.
bearbeitet = set()


while True:
    kandidat = None

    # Zuerst die gesamte Matrix nach Zellen mit mindestens zwei
    # markierten Nachbarn durchsuchen.
    for zeile in range(n - 2, 0, -1):
        for spalte in range(1, n - 1):
            position = (zeile, spalte)

            if (
                position not in bearbeitet
                and ist_kandidat(zeile, spalte) >= 2
            ):
                kandidat = position
                break

        if kandidat is not None:
            break

    # Nur wenn es keinen solchen Kandidaten gibt:
    # eine Zelle mit genau einem markierten Nachbarn suchen.
    if kandidat is None:
        for zeile in range(n - 2, 0, -1):
            for spalte in range(1, n - 1):
                position = (zeile, spalte)

                if (
                    position not in bearbeitet
                    and ist_kandidat(zeile, spalte) == 1
                ):
                    kandidat = position
                    break

            if kandidat is not None:
                break

    if kandidat is None:
        break

    zeile, spalte = kandidat
    bearbeitet.add(kandidat)

    if bearbeite_zelle(zeile, spalte, naechster_wert):
        naechster_wert += 1




# Matrix ausgeben
for zeile in A:
    print(" ".join(f"{wert:2d}" for wert in zeile))

print(f"\nBearbeitete Ausgangszellen: {len(bearbeitet)}")
print ("X und Y werte") 
print(X)
print(Y)