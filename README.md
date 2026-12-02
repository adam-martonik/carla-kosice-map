# carla-kosice-map

Realistická mapa **Košíc pre CARLA** – križovatky, pruhy, priechody, semafory a dopravné značky –
skladaná **po dlaždiciach**, kým nepokryje celé mesto.

Zdroje:
- **OpenStreetMap** (Overpass) – geometria ciest, počty pruhov, odbočovacie pruhy (`turn:lanes`), chodníky, priechody, električka, semafory, STOP / daj prednosť.
- **Mapillary** (API v4, `map_features`) – reálne detegované dopravné značky s polohou a smerom, semafory a zebry z fotiek ulíc. Dopĺňajú a overujú OSM.
- **SUMO netconvert** – OSM → OpenDRIVE (tvar križovatiek, prepojenia pruhov, priechody).

Súvisiaci repozitár na scenáre z videí: [carla-video-to-xosc](https://github.com/adam-martonik/carla-video-to-xosc) – výstupné `.xodr` sa dá použiť ako road network pre jeho `.xosc` scenáre.

## Ako to funguje

```
dlaždice (~1.1 x 1.1 km)            config/kosice.json – 18 x 17 = 306 dlaždíc cez celé mesto
  │ fetch    OSM (Overpass, +150 m presah)  +  Mapillary map_features    -> data/cache/
  ▼
región = ľubovoľná množina dlaždíc (rastie od centra po špirále)
  │ 1. zlúčenie OSM dlaždíc + obohatenie z Mapillary
  │      semafor z Mapillary pri križovatke bez semaforu v OSM -> highway=traffic_signals
  │      zebra z Mapillary bez priechodu v OSM               -> highway=crossing (nový uzol v ceste)
  │ 2. netconvert -> OpenDRIVE (jednotná projekcia tmerc so stredom na Hlavnej, bez normalizácie)
  │ 3. semafory pre CARLA: 1 semafor (type 1000001) na príjazd, protiidúce príjazdy v jednej fáze,
  │      controllery naviazané na <junction> -> CARLA ich cyklí ako skupinu
  │ 4. značky: Mapillary (+ OSM STOP / daj prednosť) -> najbližšia cesta, smer jazdy podľa
  │      natočenia značky, umiestnenie 0.6 m za obrubníkom, validity = jazdné pruhy daného smeru
  ▼
output/<región>/<región>.xodr   (+ .osm obohatené, .net.xml, _signs.geojson, report.json)
```

Celé mesto sa **nikdy nelepí z hotových .xodr** – región sa vždy stavia naraz z cache surových dát,
takže cesty cez hranice dlaždíc sú spojité. Všetky dlaždice zdieľajú jeden súradnicový systém
(stred: 48.7203 N, 21.2581 E), takže súradnice v CARLA sú stabilné, aj keď mapa rastie.

## Inštalácia

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

Mapillary token (klientsky token z https://www.mapillary.com/dashboard/developers) – do súboru `.env`:

```
MAPILLARY_TOKEN=MLY|...
```

Bez tokenu pipeline beží len z OSM (značky iba z OSM STOP / daj prednosť).

## Postup po kúskoch

```powershell
.venv\Scripts\python -m kosicemap status              # mriežka: . čaká, f stiahnuté, B postavené, V overené
.venv\Scripts\python -m kosicemap next 4              # ďalšie dlaždice (špirála od centra)
.venv\Scripts\python -m kosicemap grow 4 --name kosice   # stiahni 4 ďalšie a prestav región zo všetkého hotového
.venv\Scripts\python -m kosicemap build r09c07:r11c09 --name centrum   # konkrétny obdĺžnik dlaždíc
.venv\Scripts\python -m kosicemap verify r10c08 --note "skontrolované v CARLA"
.venv\Scripts\python -m kosicemap coverage            # output/coverage.html – mapa postupu + umiestnené značky
```

`data/tiles.json` je denník postupu (commitovaný) – kto čo stiahol, postavil a overil.

## Načítanie do CARLA

So spusteným CARLA serverom (Python balík `carla` v rovnakej verzii ako server):

```powershell
.venv\Scripts\python carla_tools\load_map.py output\centrum\centrum.xodr --goto r10c08 --draw-signs 120
```

Použije OpenDRIVE standalone režim (`generate_opendrive_world`): vytvorí cestu, chodníky, semafory
a značky a vypíše, čo CARLA reálne vytvorila (landmarky podľa typu, semafory, skupiny) na porovnanie
s `report.json`. `--draw-signs` vykreslí popisky a smer každej značky.

Pre plnú vizuálnu kvalitu (budovy, vodorovné značenie) sa dá ten istý `.xodr` naimportovať cez
RoadRunner / CARLA editor, alebo obohatený `<región>.osm` použiť v CARLA Digital Twin nástroji.

## Mapovanie značiek

`config/sign_mapping.json`: regex na Mapillary `object_value` → OpenDRIVE `type/subtype/value`
(kódy StVO, ktoré CARLA rozpoznáva – slovenské značky sú podľa Viedenského dohovoru, význam sedí).
Hodnoty, ktoré sa nenamapovali, sú v `report.json` → `mapillary_unmapped_sign_values` – stačí pridať riadok.

## Kontrola kvality (report.json)

- `enrich.tls_added` – semafory doplnené z Mapillary, `osm_tls_without_mapillary` – OSM semafory, ktoré Mapillary v pokrytej oblasti nevidí (na ručnú kontrolu)
- `traffic_lights` – počet semaforov / programov / fázových skupín
- `signs.placed`, `duplicates_merged`, `unplaced` – značky; `<región>_signs.geojson` na prehliadnutie v mape

## Testy

```powershell
.venv\Scripts\python -m unittest discover -s tests -t .
```

Bez siete a bez CARLA (syntetické OpenDRIVE a OSM).

## Licencie dát

OSM © prispievatelia OpenStreetMap (ODbL). Mapillary dáta CC BY-SA. Pri zdieľaní máp uveďte zdroje.
