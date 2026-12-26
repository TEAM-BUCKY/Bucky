# Meetprotocol echte robot

De meetprogramma's staan in `robot/src/tests/measure/`. Ze zijn getest in de simulator, nog niet op de
echte robot.

## Zo werkt elke meting

1. Zet in `robot/src/main.cpp` het programma op de regel `#define RUN_TEST ...` (zie de tabel).
2. Zet het op de robot: `pio run -t upload` in de map `robot/`. Opstarten duurt ongeveer 5 s.
3. Sluit de seriële monitor, anders is de poort bezet.
4. Start in `simulation/backend/` het commando uit de tabel. Het script stopt vanzelf na een volledige
   meting. Een half gemiste meting telt niet mee.
5. Het resultaat staat in `pws_resultaten/robot/tabellen.md` en `pws_resultaten/gemeten.json`.

Zet na afloop `RUN_TEST` terug.

Elk commando begint met `uv run --extra pws python scripts/pws.py meet`:

| Meting | Programma | Commando |
|---|---|---|
| Sonar | `testMeasureSonar` | `sonar --port /dev/ttyACM0 --zijde voor --afstand 50` |
| Kompas | `testMeasureCompass` | `kompas --port /dev/ttyACM0` |
| IR | `testMeasureIR` | `ir --port /dev/ttyACM0 --afstand 30 --hoek 0` |
| Versnelling | `testMeasureAccel` | `versnelling --port /dev/ttyACM0` |
| Rijrichting | `testMeasureDirection` | `richting --port /dev/ttyACM0` |
| Rekentijd | `testMeasureTiming` | `rekentijd --port /dev/ttyACM0` |

Meet je een plek opnieuw, dan vervangt dat de oude meting. Met `--log bestand.txt` lees je opgeslagen
uitvoer in plaats van de poort.

## Opmeten met een liniaal (eerst doen)

- **rs**: van het midden van de robot tot de voorkant van een sonar. De code gebruikt 11 cm. Dat is een
  aanname, geen meting. Wijkt het af, pas dan `mountRadiusCm` aan in `robot/src/strategy/SonarPosition.h`.
- **Straal van de IR-ring**: de PWS zegt 85 mm, de code gebruikt 87 mm.
- **Hoogte van de sonars**: alleen onder 10 cm zien ze de doelen (§7.1).

## Per meting

**Sonar (§8.2.2, σ0).** Robot stil, sonar recht op een vlakke wand. `--afstand` is de afstand van de
*sonar* tot de wand, niet van het midden van de robot. Meet op 20, 50, 100 en 150 cm. Meet op 50 cm ook de
andere drie sonars met `--zijde rechts`, `achter` en `links`.

**Kompas (§8.2.1, rψ).** Zet de robot op een blok met de **wielen vrij van de grond**. Eerst 200
metingen met stille motoren. Druk daarna op knop 1: de wielen gaan draaien en er volgen 200 metingen.

**IR (§6.2, baseline, K en σ).** Meet eerst zonder bal: `--afstand 0`. Leg dan de bal neer en meet vanaf het
midden van de robot tot het midden van de bal. De hoek gaat met de klok mee, 0° is recht vooruit. Meet
minstens deze plekken: 25, 40, 60 en 90 cm bij 0°, en 40 cm bij 5°, 10° en 15°. De scheve plekken zijn
nodig om σ te bepalen. Vanaf 3 plekken met bal rekent het script K en σ uit.

**Versnelling (§8.2.2, offset).** Robot stil op een vlakke vloer. Duurt ongeveer 6 s.

**Rijrichting (§4).** De robot **rijdt**: midden op een leeg veld, voorkant naar het doel van de
tegenstander. Knop 1 start elke rit van 0,6 s, 8 ritten in stappen van 45°. Zet hem na elke rit terug in het
midden, recht vooruit. Houd hem de eerste keer in de gaten: de snelheid op de echte robot is niet bekend.
Klopt de afstand rs niet, dan verandert dat niets aan deze meting.

**Rekentijd (§8.3).** Robot hoeft niets te doen. Meet de tijd van de fit en de filters in µs.

## Simulatie met jouw ruis

```
uv run --extra pws python scripts/pws.py run h6 h7 h8 --gemeten pws_resultaten/gemeten.json
```

Dit gebruikt de gemeten ruis van sonar, kompas, versnellingsmeter en IR in plaats van aannames. K, σ en de
baseline van de IR worden alleen gerapporteerd. Vul die zelf in `IRFitConfig` in
(`robot/src/hardware/sensors/ir/IRFit.h`).
