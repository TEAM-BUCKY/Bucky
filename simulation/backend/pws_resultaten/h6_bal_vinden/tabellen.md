# §6 Bal vinden met IR

De simulatie berekent het licht van de 42 losse LED's op elke sensor, met ruis. Daarna rekent de echte robotcode de plek van de bal uit. In de simulatie hoort bij de sensoren een σ van ongeveer 12,8° (halfwaardehoek 15°). De PWS gebruikt 15,3°. Welke waarde bij de echte sensoren hoort, moet gemeten worden.

**Tabel 6.1** Gemiddelde hoekfout (°) per afstand van de bal.

| Afstand (cm) | Hoogste sensor (§6.1) | Fit, σ = 15,3° (§6.2) | Fit, σ = 12,8° | Fit, σ = 12,8° + voorspelling | Bestaande IRRing |
|---|---:|---:|---:|---:|---:|
| 14 | 7,89 | 5,84 | 4,84 | 1,36 | 3,78 |
| 17 | 7,88 | 3,76 | 3,49 | 1,81 | 1,25 |
| 20 | 7,52 | 3,44 | 2,98 | 0,76 | 0,52 |
| 25 | 6,82 | 2,53 | 1,64 | 0,57 | 0,51 |
| 30 | 7,59 | 2,36 | 1,04 | 0,39 | 0,27 |
| 40 | 7,04 | 2,20 | 0,49 | 0,23 | 0,26 |
| 50 | 7,45 | 1,81 | 0,36 | 0,33 | 0,31 |
| 70 | 7,70 | 2,02 | 0,43 | 0,43 | 0,45 |
| 90 | 7,79 | 1,99 | 0,66 | 0,65 | 0,66 |
| 120 | 7,35 | 1,86 | 1,09 | 1,08 | 1,15 |
| **Gemiddeld** | 7,50 | 2,78 | 1,70 | 0,76 | 0,92 |

![Gemiddelde hoekfout per afstand van de bal.](figuur_hoek.png)

*Figuur 6.1: Gemiddelde hoekfout per afstand van de bal.*

**Tabel 6.2** Gemiddelde afstandsfout (cm) per afstand van de bal.

| Afstand (cm) | Hoogste sensor (§6.1) | Fit, σ = 15,3° (§6.2) | Fit, σ = 12,8° | Fit, σ = 12,8° + voorspelling | Bestaande IRRing |
|---|---:|---:|---:|---:|---:|
| 14 | 24,1 | 22,2 | 20,9 | 1,6 | 16,3 |
| 17 | 14,7 | 11,1 | 9,1 | 3,1 | 7,8 |
| 20 | 9,9 | 7,8 | 4,6 | 2,1 | 1,9 |
| 25 | 7,0 | 4,4 | 1,9 | 1,1 | 0,8 |
| 30 | 7,3 | 4,2 | 1,3 | 0,7 | 0,5 |
| 40 | 7,3 | 4,1 | 1,0 | 0,7 | 0,7 |
| 50 | 10,5 | 4,8 | 0,9 | 0,8 | 0,8 |
| 70 | 14,3 | 6,8 | 1,1 | 1,1 | 1,0 |
| 90 | 19,7 | 8,5 | 1,5 | 1,5 | 1,4 |
| 120 | 25,5 | 10,9 | 3,0 | 3,0 | 3,0 |
| **Gemiddeld** | 14,0 | 8,5 | 4,5 | 1,6 | 3,4 |

![Gemiddelde afstandsfout per afstand van de bal.](figuur_afstand.png)

*Figuur 6.2: Gemiddelde afstandsfout per afstand van de bal.*

**Tabel 6.3** Hoe vaak is er een antwoord en hoe vaak is dat de verkeerde oplossing (meer dan 30 % naast de echte afstand)?

| Methode | Antwoord (%) | Verkeerde oplossing (%) |
|---|---:|---:|
| Hoogste sensor (§6.1) | 100,0 | 46,8 |
| Fit, σ = 15,3° (§6.2) | 100,0 | 27,1 |
| Fit, σ = 12,8° | 100,0 | 21,8 |
| Fit, σ = 12,8° + voorspelling | 100,0 | 1,8 |
| Bestaande IRRing | 100,0 | 15,8 |

**Tabel 6.4** Fout per aantal iteraties (σ = 12,8°).

| Iteraties | Hoekfout (°) | Afstandsfout (cm) | Verkeerde oplossing (%) |
|---|---:|---:|---:|
| 0 | 3,34 | 9,2 | 31,1 |
| 1 | 2,37 | 5,4 | 24,6 |
| 2 | 2,08 | 4,9 | 23,9 |
| 3 | 1,86 | 4,7 | 22,2 |
| 4 | 1,70 | 4,5 | 21,8 |
| 6 | 1,48 | 4,3 | 21,3 |
| 10 | 1,40 | 4,3 | 20,6 |
| 20 | 1,39 | 4,2 | 20,6 |

**Tabel 6.5** Invloed van de constanten; elke regel past er één extra aan.

| Instelling | Hoekfout (°) | Afstandsfout (cm) | Sensoren gebruikt |
|---|---:|---:|---:|
| Zoals in de PWS | 2,81 | 8,3 | 12,0 |
| Verzadigingsgrens 2300 in plaats van 4013 | 2,81 | 8,4 | 12,0 |
| Ook straal 87 mm in plaats van 85 mm | 2,78 | 8,5 | 12,0 |
| Ook σ = 12,8° in plaats van 15,3° | 1,70 | 4,5 | 12,0 |

**Tabel 6.6** Klopt de covariantie C? Wat de fit (σ = 12,8°) zelf opgeeft, tegenover de gemeten spreiding tussen frames en de echte fout.

| Afstand (cm) | σ volgens C (cm) | Gemeten spreiding (cm) | Echte fout (cm) |
|---|---:|---:|---:|
| 14 | 0,14 | 0,06 | 20,95 |
| 17 | 1,25 | 0,23 | 9,10 |
| 20 | 5,15 | 0,40 | 4,58 |
| 25 | 0,52 | 0,10 | 1,86 |
| 30 | 0,26 | 0,10 | 1,25 |
| 40 | 0,19 | 0,09 | 0,95 |
| 50 | 0,26 | 0,16 | 0,87 |
| 70 | 0,70 | 0,44 | 1,11 |
| 90 | 1,43 | 0,92 | 1,49 |
| 120 | 3,49 | 2,19 | 2,96 |
