# LiDAR-alapú akadályelkerülés és térképezés UAV platformon

**LiDAR-alapú autonóm térképezés és navigáció fejlesztése UAV platformon**
Bor Gergő Tétény · Pázmány Péter Katolikus Egyetem, ITK · Mérnökinformatikus BSc, 2026
Témavezető: Dr. Zsedrovits Tamás

Python-alapú navigációs algoritmus, amely egy **Quanser QDrone 2** fedélzetén fut. A drónra szerelt Intel RealSense L515 LiDAR-kamera mélységi adataiból akadályokat érzékel, megkeresi a pályán lévő objektumokat és térképet készít.
## Működés

- A LiDAR látóterét **öt zónára** bontja (bal, bal–közép, közép, jobb–közép, jobb), és zónánként átlagtávolságot és közeli pont arányt számol.
- **Állapotgép** dönt a mozgásról: `SAVING` → `SLAM` (kereső pásztázás) → `SEARCHING` (ráállás) → `MAPPING` (körberepülés, mindig balról) → `HATAR` (határok frissítése) → `SLAM`.
- A drón és a vezérlő számítógép között **TCP-kapcsolat** van, a pozíciót **OptiTrack** méri.
- A `DEAD` parancs elmenti az állapotot a `save.txt` fájlba, így lemerült akkumulátor után a működés folytatható.

## Fájlok

A repó öt fájlból áll:

| Fájl | Tartalom |
|---|---|
| `dron.py` | A navigációs algoritmus, ez a drónon futó program |
| `egy_akadály.txt` | Naplófájl az egy akadályos méréshez (a dolgozat 6.1–6.3. szakasza) |
| `első_akadály.txt.txt` | Naplófájl a több akadályos méréshez (a dolgozat 6.4. szakasza) |
| `második_akadály.txt` | Naplófájl a több akadályos méréshez (a dolgozat 6.4. szakasza) |
| `save.txt` | Mentési fájl a több akadályos méréshez (a dolgozat 6.4. szakasza) |


## Hardver és szoftver

- Quanser QDrone 2 (NVIDIA Jetson Xavier NX)
- Intel RealSense L515 (nem azonos a drón gyári RGB-D kamerájával), egyedi 3D nyomtatott tartóval
- OptiTrack rendszer (8 kamera), drónketrec; használható pálya kb. 5 × 6 m
- Python 3, NumPy, Intel RealSense SDK
- MATLAB/Simulink + Quanser QUARC (a Quanser `MissionServer` és `PositionControl` modelljei)
- Térképezéshez: ROS, RTAB-Map

## Használat
1. Indítsd el a `MissionServer`, majd a `PositionControl` modellt a vezérlő számítógépen.
2. A távirányítóval szállítsd fel a drónt, majd indítsd el a Python programot.
3. A program kiírja a javasolt döntést, és bekéri az elküldendő parancsot: `B` (balra), `J` (jobbra), `E` (előre), `BF` (balra fordulás), `DEAD` (mentés).

Vészleállítás a távirányító gombjával lehetséges, de a drón ilyenkor lezuhan, ezért csak valódi veszély esetén használd. A részletes indítási és leállítási lépések a dolgozat 3. fejezetében találhatók.
