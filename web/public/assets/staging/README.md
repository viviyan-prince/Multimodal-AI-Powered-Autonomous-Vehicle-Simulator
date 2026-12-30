# Sketchfab Vehicle Asset Staging Folder

Place legally downloaded **CC-BY** Sketchfab archives or `.glb`/`.gltf` files here, then run:

```powershell
.venv\Scripts\python scripts\inspect_staging_vehicles.py
```

The script validates geometry, triangle counts, bounding boxes, wheel nodes, animations, and prints `manifest.json` + `THIRD_PARTY.md` entries.

## Permitted Free CC-BY Assets (Download manually while signed into Sketchfab)

Sketchfab's `/download` API returns `401 Unauthorized` without a user login/token, so these 7 CC-BY models must be downloaded by you from Sketchfab (glTF/GLB preferred):

1. **Low Poly Autorickshaw aka TukTuk** (`Nirmal.Justin`, CC Attribution, 4,800 faces)
   - https://sketchfab.com/3d-models/low-poly-autorickshaw-aka-tuktuk-c7c87455ad014b3f9fc8c9fb2d164a61
2. **Bus Simulator India - Traffic Cars** (`vj32621`, CC Attribution, 49,783 faces — 21-vehicle pack; needs splitting in Blender if exporting individual prefabs)
   - https://sketchfab.com/3d-models/bus-simulator-india-traffic-cars-a0c72a6277bf4301bb3e5db4ccb194b6
3. **Rider** (`syedabbas0815`, CC Attribution, 14,508 faces, 4 animations)
   - https://sketchfab.com/3d-models/rider-7c5da195bf6a4323a37390b299efba0c
4. **Indian Bus** (`khatriparth`, CC Attribution, 50,337 faces)
   - https://sketchfab.com/3d-models/indian-bus-67b7998f0f3341a8a96655f96adc1a77
5. **Ashok leyland bus** (`rmihir560`, CC Attribution, 2,530 faces)
   - https://sketchfab.com/3d-models/ashok-leyland-bus-5f69ce56924a4578a0ab86eb827749d9
6. **TATA TRUCK** (`shreyanshchaurasia13`, CC Attribution, 49,986 faces)
   - https://sketchfab.com/3d-models/tata-truck-52bb6a5e030c4fde8c3e0ee977447f4f
7. **BOLERO MAXITRUCK** (`shreyanshchaurasia13`, CC Attribution, 407,510 faces — **requires decimation** to < 25k tris for instanced traffic)
   - https://sketchfab.com/3d-models/bolero-maxitruck-e8a1eed782024ab9936238885d48eb9e

## Blocked Assets (DO NOT USE / DO NOT DOWNLOAD)

- **Egyptian Tuk Tuk – 3D Vehicle Asset** (`mahmoudabdelsalam341`, `8419e1a79332495d815550b89e53bb8d`): `isDownloadable: false`, **no license** (`null`), 159,514 faces.
- **Mini Truck Pick Up Rickshaw** (`3DHorse`, `a1b859980f22459dbe6b82e9cc369266`): `isDownloadable: false`, **Standard paid store license (\$69.00)**, 737,099 faces.
