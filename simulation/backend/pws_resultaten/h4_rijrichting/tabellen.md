# §4 Rijden in richting

Gemeten in de simulatie met de echte robotcode (`Motors`): de PWM op de pinnen wordt omgerekend naar wielsnelheden en daarna naar de beweging van de robot. Slip zit niet in dit model. De dode zone van 38 % is een aanname van de simulatie.

**Tabel 4.1** Gemiddelde richtingsfout (°) per ingestelde snelheid.

| Situatie | s = 30 % | s = 60 % | s = 100 % | Grootste fout | Snelheid t.o.v. gewenst |
|---|---:|---:|---:|---:|---:|
| Ideaal: snelheid evenredig met PWM | 0,56 | 0,00 | 0,00 | 3,3 | 1,00 |
| Dode zone 38 %, niet gecompenseerd | 90,00 | 4,02 | 3,98 | 180,0 | 0,42 |
| Dode zone 38 %, minimum-PWM 38 % | 0,56 | 0,00 | 0,00 | 3,3 | 1,00 |
| Dode zone 38 %, minimum-PWM 50 % (robotcode nu) | 4,95 | 4,28 | 2,97 | 10,2 | 1,30 |
| Goed gecompenseerd, motoren 5 % verschillend | 1,26 | 0,85 | 0,85 | 6,3 | 1,00 |
| Goed gecompenseerd, motoren 10 % verschillend | 1,99 | 1,70 | 1,70 | 9,5 | 1,01 |

![Richtingsfout per ingestelde richting bij s = 60 %.](figuur_richtingsfout.png)

*Figuur 4.1: Richtingsfout per ingestelde richting bij s = 60 %.*
