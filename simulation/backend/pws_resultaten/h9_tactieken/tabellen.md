# §9 Tactieken

Elk paar speelt 10 wedstrijden van 2 × 7 minuten. De getrainde modellen zijn de V5-versies (`best_model`), elk één keer getraind met 20 miljoen stappen; gebruikt is de versie met de beste evaluatie, na 12 tot 17 miljoen stappen. Een andere training van hetzelfde algoritme kan een andere uitslag geven.

**Tabel 9.1** Eindstand van het toernooi.

| Tactiek | Gespeeld | Winst | Gelijk | Verlies | Voor | Tegen | Saldo | Punten | Elo |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| FSM + PPO | 80 | 80 | 0 | 0 | 7879 | 765 | 7114 | 240 | 1472 |
| DSAC | 80 | 65 | 0 | 15 | 3148 | 2013 | 1135 | 195 | 1217 |
| PPO | 80 | 63 | 0 | 17 | 5227 | 1505 | 3722 | 189 | 1154 |
| Potentiaalveld (APF) | 80 | 48 | 0 | 32 | 6413 | 4348 | 2065 | 144 | 1059 |
| Finite state machine | 80 | 37 | 0 | 43 | 7095 | 4493 | 2602 | 111 | 1050 |
| Behaviour tree | 80 | 37 | 0 | 43 | 7132 | 4933 | 2199 | 111 | 1016 |
| C51 | 80 | 19 | 0 | 61 | 1250 | 6316 | −5066 | 57 | 804 |
| SAC | 80 | 10 | 0 | 70 | 910 | 9044 | −8134 | 30 | 714 |
| FSM + SAC | 80 | 1 | 0 | 79 | 678 | 6315 | −5637 | 3 | 513 |

![Punten per tactiek.](figuur_punten.png)

*Figuur 9.1: Punten per tactiek.*

**Tabel 9.2** Gedrag per wedstrijd.

| Tactiek | Balbezit (%) | Schoten | Op doel | Uit het veld | Snelheid (m/s) | Doelpunten | Tegendoelpunten |
|---|---:|---:|---:|---:|---:|---:|---:|
| FSM + PPO | 8,2 | 467,2 | 46,9 | 0,5 | 1,54 | 98,5 | 9,6 |
| DSAC | 5,3 | 191,7 | 15,7 | 22,8 | 2,23 | 39,4 | 25,2 |
| PPO | 7,4 | 377,6 | 30,8 | 0,0 | 1,53 | 65,3 | 18,8 |
| Potentiaalveld (APF) | 5,3 | 66,2 | 34,9 | 0,0 | 1,61 | 80,2 | 54,4 |
| Finite state machine | 6,3 | 75,0 | 39,5 | 0,0 | 1,82 | 88,7 | 56,2 |
| Behaviour tree | 6,4 | 72,0 | 39,0 | 0,0 | 1,86 | 89,2 | 61,7 |
| C51 | 2,1 | 2,1 | 0,0 | 17,7 | 1,32 | 15,6 | 79,0 |
| SAC | 1,2 | 114,0 | 71,0 | 90,1 | 2,74 | 11,4 | 113,0 |
| FSM + SAC | 0,8 | 71,5 | 20,5 | 79,1 | 1,52 | 8,5 | 78,9 |

**Tabel 9.3** Onderlinge uitslagen: winst-gelijk-verlies van de tactiek links.

| Tactiek | FSM + PPO | DSAC | PPO | Potentiaalveld (APF) | Finite state machine | Behaviour tree | C51 | SAC | FSM + SAC |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| FSM + PPO |  | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 |
| DSAC | 0-0-10 |  | 7-0-3 | 9-0-1 | 10-0-0 | 9-0-1 | 10-0-0 | 10-0-0 | 10-0-0 |
| PPO | 0-0-10 | 3-0-7 |  | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 |
| Potentiaalveld (APF) | 0-0-10 | 1-0-9 | 0-0-10 |  | 7-0-3 | 10-0-0 | 10-0-0 | 10-0-0 | 10-0-0 |
| Finite state machine | 0-0-10 | 0-0-10 | 0-0-10 | 3-0-7 |  | 4-0-6 | 10-0-0 | 10-0-0 | 10-0-0 |
| Behaviour tree | 0-0-10 | 1-0-9 | 0-0-10 | 0-0-10 | 6-0-4 |  | 10-0-0 | 10-0-0 | 10-0-0 |
| C51 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 |  | 10-0-0 | 9-0-1 |
| SAC | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 |  | 10-0-0 |
| FSM + SAC | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 0-0-10 | 1-0-9 | 0-0-10 |  |
