# §5 Rijden naar een punt

1482 scenario's per algoritme. De topsnelheid is bij alle algoritmes 50 %. Met ruis betekent: de plek van de bal heeft σ = 2 cm ruis en het kompas 1°. De beste waarden zijn gezocht met ruis.

**Tabel 5.1** Algoritmes vergeleken met het cijfer uit §5.2.2, zonder ruis.

| Algoritme | Cijfer | Geslaagd (%) | Tijd (s) | Verkeerd geraakt (%) | Bal terug (cm) | Robot uit (%) | Bal uit (%) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Bissectrice, C = 20 cm | 87,1 | 95,0 | 0,30 | 0,4 | 0,00 | 14,2 | 0,0 |
| Bissectrice, C = 12 cm | 89,6 | 95,8 | 0,25 | 0,9 | 0,01 | 8,6 | 0,1 |
| Bissectrice, C = 14 cm (beste) | 89,1 | 95,5 | 0,26 | 0,7 | 0,01 | 9,1 | 0,1 |
| Proportional navigation, standaard | 5,3 | 63,7 | 0,23 | 46,3 | 10,69 | 7,0 | 30,5 |
| Proportional navigation, N = 2,5, nepsnelheid 1,5 (beste) | 56,4 | 85,2 | 0,74 | 7,7 | 4,58 | 30,4 | 3,2 |

**Tabel 5.2** Dezelfde vergelijking, met ruis op de sensoren.

| Algoritme | Cijfer | Geslaagd (%) | Tijd (s) | Verkeerd geraakt (%) | Bal terug (cm) | Robot uit (%) | Bal uit (%) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Bissectrice, C = 20 cm | 85,5 | 94,5 | 0,30 | 1,3 | 0,40 | 14,2 | 0,3 |
| Bissectrice, C = 12 cm | 85,6 | 94,5 | 0,26 | 3,2 | 0,83 | 8,8 | 1,2 |
| Bissectrice, C = 14 cm (beste) | 85,8 | 94,5 | 0,26 | 2,5 | 0,80 | 9,1 | 1,0 |
| Proportional navigation, standaard | 7,2 | 65,2 | 0,23 | 47,0 | 10,96 | 6,9 | 29,4 |
| Proportional navigation, N = 2,5, nepsnelheid 1,5 (beste) | 54,7 | 84,3 | 0,74 | 8,6 | 4,57 | 31,6 | 3,6 |

**Tabel 5.3** Controle met ruis, een andere seed en andere startposities (§3.3).

| Algoritme | Cijfer | Geslaagd (%) | Tijd (s) | Verkeerd geraakt (%) | Bal terug (cm) | Robot uit (%) | Bal uit (%) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Bissectrice, C = 20 cm | 88,7 | 95,6 | 0,26 | 0,6 | 0,01 | 12,1 | 0,0 |
| Bissectrice, C = 12 cm | 89,3 | 96,4 | 0,22 | 5,2 | 0,10 | 6,9 | 0,0 |
| Bissectrice, C = 14 cm (beste) | 90,3 | 96,3 | 0,22 | 2,2 | 0,03 | 7,0 | 0,1 |
| Proportional navigation, standaard | −0,5 | 61,7 | 0,20 | 50,1 | 11,71 | 6,9 | 32,6 |
| Proportional navigation, N = 2,5, nepsnelheid 1,5 (beste) | 57,2 | 85,5 | 0,67 | 10,2 | 3,71 | 33,4 | 6,2 |

**Tabel 5.4** Invloed van de afstand C, met en zonder ruis.

| C (cm) | Cijfer zonder ruis | Verkeerd geraakt zonder ruis (%) | Cijfer met ruis | Verkeerd geraakt met ruis (%) |
|---|---:|---:|---:|---:|
| 6 | 77,3 | 20,4 | 74,9 | 19,6 |
| 8 | 88,4 | 9,4 | 82,6 | 10,3 |
| 10 | 88,7 | 3,9 | 84,6 | 5,3 |
| 12 | 89,6 | 0,9 | 85,6 | 3,2 |
| 14 | 89,1 | 0,7 | 85,8 | 2,5 |
| 16 | 88,5 | 0,6 | 85,7 | 2,0 |
| 18 | 88,0 | 0,5 | 85,7 | 1,8 |
| 20 | 87,1 | 0,4 | 85,5 | 1,3 |
| 22 | 86,2 | 0,3 | 85,1 | 0,9 |
| 24 | 82,7 | 0,1 | 83,3 | 0,7 |

![Gemiddeld cijfer per afstand van C achter de bal.](figuur_c.png)

*Figuur 5.1: Gemiddeld cijfer per afstand van C achter de bal.*

![Cijfer per startplek van de robot. 0° = achter de bal (goed), 180° = voor de bal.](figuur_hoek.png)

*Figuur 5.2: Cijfer per startplek van de robot. 0° = achter de bal (goed), 180° = voor de bal.*
