# §8 Signaal met ruis

48 ritten van 6 s met een rollende bal. Alle methodes krijgen precies dezelfde metingen van de gesimuleerde sensoren. Elke rit heeft naast ruis ook een vaste afwijking: versnellingsmeter σ = 10 mg, geluidssnelheid σ = 1 %, helderheid van de bal σ = 10 %. Een fout die groter is dan de diagonaal van het veld (304 cm) telt als 304 cm. Een rit is ontspoord als het balfilter gemiddeld meer dan 50 cm fout zit.

De encoders in de simulatie slippen niet. De oude EKF met encoders is daardoor te goed.

De constanten van de oude EKF zijn niet geoptimaliseerd.

**Tabel 8.1** Gevonden parameters: qψ en σa met de methode uit §3.3, σb als de beste waarde uit de volgende tabel.

| Parameter | Startwaarde | Gevonden |
|---|---:|---:|
| qψ (rad²/s) | 0,5 | 0,017 |
| σa (cm/s²) | 60 | 145 |
| σb, R = C (cm/s²) | 300 | 30000 |
| σb, met modelfout en herstart (cm/s²) | 300 | 30000 |
| σb, R = C, IR-cyclus 833 µs (cm/s²) | 300 | 10000 |
| σb, met modelfout en herstart, 833 µs (cm/s²) | 300 | 2000 |

**Tabel 8.2** Gemiddelde fout van het balfilter (cm) per waarde van σb.

| σb (cm/s²) | R = C, 26,7 ms | met modelfout, 26,7 ms | R = C, 833 µs | met modelfout, 833 µs |
|---|---:|---:|---:|---:|
| 100 | 17,32 | 7,36 | 90,38 | 10,11 |
| 300 | 8,54 | 6,39 | 44,86 | 9,96 |
| 1000 | 7,63 | 7,08 | 15,37 | 6,94 |
| 2000 | 6,50 | 6,33 | 18,02 | 5,64 |
| 5000 | 5,88 | 5,59 | 10,72 | 7,08 |
| 10000 | 5,82 | 6,33 | 7,37 | 7,91 |
| 20000 | 5,75 | 5,62 | 18,90 | 9,47 |
| 30000 | 5,65 | 5,59 | 11,36 | 11,60 |

![Gemiddelde fout van het balfilter per waarde van σb.](figuur_sigma_b.png)

*Figuur 8.1: Gemiddelde fout van het balfilter per waarde van σb.*

**Tabel 8.3** Gemiddelde fout van de positie van de robot (cm).

| Methode | Zonder tegenstander | Andere seed | Met tegenstander |
|---|---:|---:|---:|
| Ruwe meting (§7) | 2,14 | 2,05 | 6,87 |
| Gemiddelde van 5 metingen | 5,91 | 5,96 | 11,76 |
| Positiefilter (§8.2.2) | 0,67 | 0,64 | 1,05 |
| Oude EKF, zonder encoders | 2,87 | 2,79 | 13,72 |
| Oude EKF, met encoders | 2,67 | 2,61 | 4,44 |

![Gemiddelde fout van de positie van de robot.](figuur_positie.png)

*Figuur 8.2: Gemiddelde fout van de positie van de robot.*

**Tabel 8.4** Gemiddelde fout van de positie van de bal (cm), IR-cyclus 26,7 ms zoals in de robotcode. De fit gebruikt σ = 12,8°, passend bij de simulatie.

| Methode | Zonder tegenstander | Andere seed | Met tegenstander |
|---|---:|---:|---:|
| Hoogste sensor (§6.1) | 23,29 | 23,30 | 24,41 |
| Ruwe fit (§6.2) | 5,74 | 5,70 | 7,11 |
| Gemiddelde van 5 fits | 6,22 | 6,11 | 7,32 |
| Gemiddelde van 50 fits | 23,29 | 23,31 | 24,24 |
| Oude EKF met IRRing | 5,32 | 5,03 | 6,32 |
| Balfilter (§8.2.3), startwaarden | 10,34 | 11,76 | 12,90 |
| Balfilter (§8.2.3), geoptimaliseerd | 5,65 | 5,66 | 7,08 |
| Balfilter (§8.2.3), met modelfout en herstart | 5,59 | 5,64 | 7,04 |

![Gemiddelde fout van de positie van de bal (IR-cyclus 26,7 ms).](figuur_bal.png)

*Figuur 8.3: Gemiddelde fout van de positie van de bal (IR-cyclus 26,7 ms).*

**Tabel 8.5** Hetzelfde als de IR-ring elke 833 µs een meting zou geven, zoals de PWS aanneemt (cm).

| Methode | Fout (cm) |
|---|---:|
| Hoogste sensor (§6.1) | 22,27 |
| Ruwe fit (§6.2) | 4,89 |
| Gemiddelde van 5 fits | 4,61 |
| Gemiddelde van 50 fits | 4,47 |
| Oude EKF met IRRing | 4,33 |
| Balfilter (§8.2.3), geoptimaliseerd | 7,37 |
| Balfilter (§8.2.3), met modelfout en herstart | 5,64 |

**Tabel 8.6** Gemiddelde fout van de kijkrichting (°).

| Methode | Fout | Andere seed |
|---|---:|---:|
| Ruw kompas | 1,07 | 1,00 |
| Kijkrichtingsfilter (§8.2.1) | 0,92 | 0,85 |
| Oude EKF | 0,86 | 0,81 |

**Tabel 8.7** Controle van R en Q: gemiddelde d² van de goedgekeurde metingen (doel: 1 voor een sonar, 2 voor de bal) en het deel dat is afgekeurd.

| Instelling | d² sonar | Sonar afgekeurd (%) | d² bal | Bal afgekeurd (%) | Herstarts bal per rit | Ritten ontspoord (%) |
|---|---:|---:|---:|---:|---:|---:|
| Startwaarden | 1,26 | 2,2 | 2,51 | 27,0 | 0,00 | 2,1 |
| Geoptimaliseerd | 1,15 | 1,4 | 0,23 | 0,1 | 0,00 | 0,0 |
| Met modelfout en herstart | 1,15 | 1,4 | 0,07 | 0,0 | 0,00 | 0,0 |
| Geoptimaliseerd, 833 µs | 1,15 | 1,5 | 1,29 | 12,2 | 0,00 | 2,1 |
| Met modelfout en herstart, 833 µs | 1,15 | 1,5 | 0,17 | 0,1 | 0,31 | 0,0 |

**Tabel 8.8** Wat gebeurt er als de robot niet recht blijft staan?

| Robot zwaait tot (°) | Ruwe meting (cm) | Positiefilter (cm) | Oude EKF, met encoders (cm) |
|---|---:|---:|---:|
| 0 | 2,07 | 0,65 | 2,66 |
| 5 | 2,14 | 0,67 | 2,67 |
| 15 | 2,23 | 0,77 | 2,53 |
| 30 | 4,30 | 2,49 | 2,71 |
| 60 | 11,43 | 12,50 | 3,43 |

![Fout van de positie tijdens één rit (figuur acht).](figuur_rit_positie.png)

*Figuur 8.4: Fout van de positie tijdens één rit (figuur acht).*

![Fout van de positie van de bal tijdens dezelfde rit (balfilter met modelfout en herstart).](figuur_rit_bal.png)

*Figuur 8.5: Fout van de positie van de bal tijdens dezelfde rit (balfilter met modelfout en herstart).*
