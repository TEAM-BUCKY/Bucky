# §7 Positie

352 plekken verspreid over het veld, één meting per plek en kijkrichting. Elke meting krijgt ruis en een vaste fout van de geluidssnelheid (σ = 1 %). De straal van robot tot sonar (rs) is in de simulatie 11 cm.

**Tabel 7.1** Gemiddelde fout van de positie uit de formules van §7.2.

| Afwijking kijkrichting (°) | Zonder cos ψ (cm) | Met cos ψ (cm) | Som klopt (%) | Fout als de som klopt (cm) |
|---|---:|---:|---:|---:|
| 0 | 1,4 | 1,4 | 100,0 | 1,4 |
| 5 | 1,8 | 1,8 | 97,2 | 1,4 |
| 10 | 6,0 | 5,0 | 83,0 | 1,4 |
| 15 | 14,2 | 11,5 | 65,6 | 1,5 |
| 20 | 23,7 | 19,0 | 47,7 | 1,5 |
| 30 | 39,9 | 32,6 | 15,6 | 1,8 |
| 45 | 63,7 | 58,8 | 0,0 | – |

![Fout van de positie als de robot scheef staat.](figuur_kijkrichting.png)

*Figuur 7.1: Fout van de positie als de robot scheef staat.*

**Tabel 7.2** Herkennen van een tegenstander voor een sonar (kijkrichting tot 10° scheef).

| Controle | Uitkomst |
|---|---:|
| Som van twee sonars: tegenstander gevonden (%) | 100,0 |
| Som van twee sonars: vals alarm zonder tegenstander (%) | 6,4 |
| Filter (d² > 9): tegenstander gevonden (%) | 100,0 |
| Filter (d² > 9): vals alarm zonder tegenstander (%) | 1,8 |
| Plek tegenstander volgens §7 (d + rs): fout (cm) | 11,0 |
| Idem, met de straal van de tegenstander erbij (d + 2·rs): fout (cm) | 4,0 |

**Tabel 7.3** Een stilstaande robot die alleen op de versnellingsmeter rekent.

| Tijd (s) | Positie, afwijking 0 mg (m) | Positie, afwijking 5 mg (m) | Positie, afwijking 10 mg (m) | Snelheid, afwijking 0 mg (m/s) | Snelheid, afwijking 5 mg (m/s) | Snelheid, afwijking 10 mg (m/s) |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 0,00 | 0,02 | 0,05 | 0,00 | 0,05 | 0,10 |
| 2 | 0,00 | 0,10 | 0,20 | 0,00 | 0,10 | 0,20 |
| 3 | 0,01 | 0,22 | 0,44 | 0,01 | 0,15 | 0,29 |
| 4 | 0,01 | 0,39 | 0,79 | 0,01 | 0,20 | 0,39 |
| 5 | 0,02 | 0,61 | 1,23 | 0,01 | 0,25 | 0,49 |
| 6 | 0,03 | 0,88 | 1,77 | 0,01 | 0,29 | 0,59 |
| 7 | 0,03 | 1,20 | 2,40 | 0,01 | 0,34 | 0,69 |
| 8 | 0,04 | 1,57 | 3,14 | 0,01 | 0,39 | 0,78 |
| 9 | 0,05 | 1,99 | 3,97 | 0,01 | 0,44 | 0,88 |
| 10 | 0,05 | 2,45 | 4,91 | 0,01 | 0,49 | 0,98 |

![Fout van de positie met alleen de versnellingsmeter.](figuur_versnelling.png)

*Figuur 7.2: Fout van de positie met alleen de versnellingsmeter.*
