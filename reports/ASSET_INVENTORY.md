# Local 3D Vehicle Asset Inventory

Source directory (read-only, untouched): `D:\Games\Ripper\Downloads`
Inspection date: 2026-12-30 (verified via glTF JSON parser + Blender 5.3.1 import)

## 1. Discovered Local Assets

| Asset Name | File Path | Category | Format | File Size (Folder) | Textures | Animation | Rig | Geometry (Blender tris) | Licence | Import Status |
|---|---|---|---|---|---|---|---|---|---|---|
| **Scania Touring 2026** | `D:\Games\Ripper\Downloads\geyges\01- Scania.Touring.2026\24153002d63147b08241d5fa0812478d.gltf` | Coach / Bus | GLTF + 61 PNGs | 43.56 MB (50.59 MB) | 61 PNGs in folder (`0` linked in non-`_Textured` glTF; re-linked on export) | `FrontDoor`, `FrontDoor_Cycle` | None | 463,971 tris (332,660 glTF indexed) → 184,578 tris | Free Standard (`free-st`, Sketchfab) — Verified | **Imported** → `web/public/assets/vehicles/indian/scania_touring_2026.glb` (`6` wheels) |
| **Low Poly Autorickshaw aka TukTuk** | `D:\Games\Ripper\Downloads\NirmalJustin\01- Low.Poly.Autorickshaw.aka.TukTuk\c7c87455ad014b3f9fc8c9fb2d164a61_Textured.gltf` | Auto-rickshaw | GLTF (embedded) + PNG | 0.34 MB (2.72 MB) | Embedded (`1` atlas + glass) | None | None | 4,798 tris (21 meshes; loose wheels split into 3 nodes) | CC-BY 4.0 (`Nirmal.Justin`) — Verified | **Imported** → `web/public/assets/vehicles/indian/tuktuk_nirmal.glb` (`3` wheels) |
| **Rider (Game Ready Motorcycle Rider)** | `D:\Games\Ripper\Downloads\PropShop\01- Rider\7c5da195bf6a4323a37390b299efba0c_Textured.gltf` | Motorcycle Rider | GLTF (embedded) + 3 tex | 2.56 MB (6.11 MB) | Embedded (suit, skin, helmet) | `BaseLayer`, `Layer0` (arms-up wave; posed to seated riding pose in Blender) | 1 skin, 91 Mixamo bones | 14,508 Blender tris (excl. 80-tri stray `Icosphere`) | CC-BY 4.0 (`PropShop` / `syedabbas0815`) — Verified | **Imported** → `web/public/assets/vehicles/indian/rider_propshop.glb` (mounted on 4 riderless bikes) |
| **TATA TRUCK** | `D:\Games\Ripper\Downloads\ShreyanshChaurasia12\01- TATA.TRUCK\52bb6a5e030c4fde8c3e0ee977447f4f_Textured.gltf` | Heavy Truck | GLTF (embedded) + JPEG | 2.63 MB (5.67 MB) | Embedded (`1` Tripo atlas) | None | None (single fused mesh; **no separate wheels**) | 49,986 Blender tris → 18,054 tris | CC-BY 4.0 (`ShreyanshChaurasia12`) — Verified | **Imported** (lower quality Tripo scan) → `web/public/assets/vehicles/indian/tata_truck_tripo.glb` |
| **Bus Simulator India Traffic Cars** | `D:\Games\Ripper\Downloads\VillanuevaJonatan32621\01- Bus.Simulator.India\a0c72a6277bf4301bb3e5db4ccb194b6_Textured.gltf` | Mixed Indian Traffic Fleet (31 vehicles) | GLTF + 24 PNGs | 5.31 MB (25.91 MB) | 24 PNG atlases in folder (only 1 linked in Ripper glTF; **all 24 re-linked by mesh name on export**) | None | None (**separate wheels & light nodes on 30/31 vehicles**) | 33,259 glTF tris total across 31 vehicles | **CC-BY 4.0 (Unverified upstream caveat: Sketchfab title references *Bus Simulator India*, likely extracted from a commercial game — integrated per explicit user directive)** | **Imported** (all 31) → `web/public/assets/vehicles/indian/in_*.glb` + `hdr_motorbike_01.glb` |

## 2. Sub-vehicles inside `Bus Simulator India Traffic Cars` (31 models)

| Sub-model | Category | Blender Tris | Source Size (W × L × H, m) | Wheels | Built-in Rider |
|---|---|---|---|---|---|
| `IN_Bus_01` | City Bus | 1,448 | 2.69 × 8.55 × 3.35 | 4 (`Wheel_Front_L/R`, `Rear_L/R`) | No |
| `IN_Bus_02` | City Bus | 1,616 | 2.95 × 8.57 × 3.49 | 4 | No |
| `IN_Bus_03` | City Bus | 1,646 | 2.91 × 8.74 × 3.62 | 4 | No |
| `IN_Emergency_01` | Emergency / Van | 1,230 | 1.86 × 4.09 × 1.93 | 4 (`front_L/R`, `rear_L/R`) | No |
| `IN_Emergency_02` | Emergency / Van | 1,180 | 2.01 × 4.08 × 2.15 | 4 | No |
| `IN_Emergency_03` | Emergency / Mini Bus | 2,612 | 2.49 × 7.00 × 2.87 | 4 | No |
| `IN_EV_01` | Compact EV (`MG Comet`-style) | 1,102 | 1.95 × 2.91 × 1.73 | 4 | No |
| `IN_EV_02` | Compact SUV EV (`Punch`-style) | 1,194 | 2.04 × 4.10 × 1.77 | 4 | No |
| `IN_Hatchback_01..04` | Hatchbacks (4 models) | 858–876 | 1.65–1.91 × 2.94–4.00 × 1.54–1.70 | 4 each | No |
| `IN_Luxury_01..04` | Sedans / Luxury (4 models) | 789–894 | 1.88–2.03 × 4.50–5.19 × 1.38–1.49 | 4 each | No |
| `IN_Motorbike_01` | Motorcycle | 4,128 | 0.73 × 2.05 × 1.70 | 2 (`front`, `rear`) | Yes (atlas `RGB_motor.png`) |
| `IN_Motorbike_02` | Scooter / Commuter | 2,201 | 0.77 × 1.74 × 1.53 | 2 (`front`, `rear`) | Yes (`RGB_motor.png`) |
| `IN_Motorbike_03` | Motorcycle | 4,541 | 0.84 × 2.01 × 1.66 | 2 (`front`, `rear`) | Yes (`RGB_motor.png`) |
| `HDR_motorbike_01` | Motorcycle | 2,695 | 0.82 × 2.02 × 1.39 | 2 (inspecting) | Inspecting (mount `rider_propshop.glb` if absent) |
| `IN_Rickshaw_01..04` | Auto-rickshaws (4 models) | 1,338–2,682 | 1.31–1.32 × 3.01–3.09 × 1.87–2.24 | 3 each | No |
| `IN_SUV_01..04` | SUVs (4 models) | 854–874 | 1.96–2.16 × 4.20–4.37 × 1.64–1.88 | 4 each | No |
| `IN_Truck_01` | Heavy Truck (4w) | 1,794 | 2.28 × 7.41 × 3.72 | 4 | No |
| `IN_Truck_02` | Heavy Truck (6w) | 2,100 | 3.06 × 8.25 × 4.12 | 6 | No |
| `IN_Truck_03` | Heavy Truck (6w) | 1,992 | 2.98 × 8.25 × 3.51 | 6 | No |

## 3. Missing / Excluded Requested Assets

| Requested Asset | Status | Category Covered Elsewhere? | Official Page / Reason |
|---|---|---|---|
| **Egyptian Tuk-Tuk** | Excluded (not local) | Yes — `tuktuk_nirmal` + `IN_Rickshaw_01..04` | https://sketchfab.com/3d-models/egyptian-tuk-tuk-3d-vehicle-asset-8419e1a79332495d815550b89e53bb8d — not downloadable / no license on Sketchfab |
| **Mini Truck Pickup Rickshaw** | Excluded (not local) | Partially — Poly Pizza `pickup_*` + `IN_Truck_01` | https://sketchfab.com/3d-models/mini-truck-pick-up-rickshaw-a1b859980f22459dbe6b82e9cc369266 — paid Standard licence (\$69.00) |
| **Indian City Bus** | Missing (not local) | **Yes** — `IN_Bus_01..03` (city buses) + `Scania Touring 2026` (coach) | https://sketchfab.com/3d-models/indian-bus-67b7998f0f3341a8a96655f96adc1a77 (free CC-BY on Sketchfab; optional upgrade) |
| **Mahindra Bolero Maxitruck** | Missing (not local) | **Yes (generic pickups)** — existing `pickup_8-0nFArehjd.glb` (Hilux) & `pickup_4qjS9tFhsJg.glb` (L200) | https://sketchfab.com/3d-models/bolero-maxitruck-e8a1eed782024ab9936238885d48eb9e (free CC-BY on Sketchfab, high-poly 407k faces; optional upgrade) |

## 4. Existing Repository Vehicles Kept Alongside New Fleet

16 Poly Pizza GLB models remain in `web/public/assets/vehicles/`: sedans (`unqqkULtRU`, `Cz6yDaUcM9`, `x43lOScTpN`), hatchbacks (`DobtD8JyoW`, `BG0KAhmGDt`), SUVs (`xsMtZhBkxL`, `8zk4o6nALW`), pickups (`8-0nFArehjd`, `4qjS9tFhsJg`), trucks (`cXw6oiFtZ8`, `41Rsh7ds1om`, `Fy3WI3uXNQ`), bus (`4CPpvEmrMoF`), motorcycles/scooter (`0lBe-ApqJs4`, `dse64pqMKAR`, `blGLclvvdEM` — now upgraded to use posed `rider_propshop.glb` instead of procedural primitive riders).
