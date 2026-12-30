# Vehicle model licences



All models downloaded from Poly Pizza (https://poly.pizza) without login. CC-BY models require attribution (below).



| File | Model | Author | Licence | Source |

|---|---|---|---|---|

| sedan_unqqkULtRU.glb | Car | Quaternius | CC0 1.0 | https://poly.pizza/m/unqqkULtRU |

| sedan_Cz6yDaUcM9.glb | Car | Quaternius | CC0 1.0 | https://poly.pizza/m/Cz6yDaUcM9 |

| sedan_x43lOScTpN.glb | Taxi | Quaternius | CC0 1.0 | https://poly.pizza/m/x43lOScTpN |

| hatchback_DobtD8JyoW.glb | Sports Hatchback | ReppenThe303 | CC-BY 3.0 | https://poly.pizza/m/DobtD8JyoW |

| hatchback_BG0KAhmGDt.glb | Car Hatchback | Kay Lousberg | CC0 1.0 | https://poly.pizza/m/BG0KAhmGDt |

| suv_xsMtZhBkxL.glb | SUV | Quaternius | CC0 1.0 | https://poly.pizza/m/xsMtZhBkxL |

| suv_8zk4o6nALW.glb | Range Rover | IvOfficial | CC-BY 3.0 | https://poly.pizza/m/8zk4o6nALW |

| pickup_8-0nFArehjd.glb | Toyota Hilux 97 | Muhammad Reyhan | CC-BY 3.0 | https://poly.pizza/m/8-0nFArehjd |

| pickup_4qjS9tFhsJg.glb | Mitsubishi L200 | Muhammad Reyhan | CC-BY 3.0 | https://poly.pizza/m/4qjS9tFhsJg |

| truck_cXw6oiFtZ8.glb | Truck | Quaternius | CC0 1.0 | https://poly.pizza/m/cXw6oiFtZ8 |

| truck_41Rsh7ds1om.glb | Truck | Poly by Google | CC-BY 3.0 | https://poly.pizza/m/41Rsh7ds1om |

| truck_Fy3WI3uXNQ.glb | Cargo Truck | J-Toastie | CC-BY 3.0 | https://poly.pizza/m/Fy3WI3uXNQ |

| bus_4CPpvEmrMoF.glb | Bus | Poly by Google | CC-BY 3.0 | https://poly.pizza/m/4CPpvEmrMoF |

| motorcycle_0lBe-ApqJs4.glb | Motorcycle | jeremy | CC-BY 3.0 | https://poly.pizza/m/0lBe-ApqJs4 |

| motorcycle_dse64pqMKAR.glb | Motorcycle | Poly by Google | CC-BY 3.0 | https://poly.pizza/m/dse64pqMKAR |

| motorcycle_blGLclvvdEM.glb | Vespa | Jasmine Roberts | CC-BY 3.0 | https://poly.pizza/m/blGLclvvdEM |



CC-BY 3.0: https://creativecommons.org/licenses/by/3.0/ · CC0 1.0: https://creativecommons.org/publicdomain/zero/1.0/

Models are rescaled per axis to realistic dimensions and merged for instancing (a modification under CC-BY).



## Locally imported vehicles (`indian/`)

Imported read-only from `D:\Games\Ripper\Downloads` via Blender 5.3.1:

| Files | Model | Author | Licence | Source |
|---|---|---|---|---|
| `indian/scania_touring_2026.glb` | Scania Touring 2026 | geyges | Free Standard (Sketchfab) | https://sketchfab.com/3d-models/scania-touring-2026-24153002d63147b08241d5fa0812478d |
| `indian/tuktuk_nirmal.glb` | Low Poly Autorickshaw aka TukTuk | Nirmal.Justin | CC-BY 4.0 | https://sketchfab.com/3d-models/low-poly-autorickshaw-aka-tuktuk-c7c87455ad014b3f9fc8c9fb2d164a61 |
| `indian/rider_propshop.glb` | Rider (Game Ready Motorcycle Rider) | PropShop / syedabbas0815 | CC-BY 4.0 | https://sketchfab.com/3d-models/rider-7c5da195bf6a4323a37390b299efba0c |
| `indian/tata_truck_tripo.glb` | TATA TRUCK (replaced in manifest by `indian_cargo_truck_v1.glb`) | ShreyanshChaurasia12 | CC-BY 4.0 | https://sketchfab.com/3d-models/tata-truck-52bb6a5e030c4fde8c3e0ee977447f4f |
| `indian/indian_cargo_truck_v1.glb` | BHARAT-X Heavy Cargo Truck (invented branding, `TN 09 GT 4821`) | Project original (Blender 5.3.1 scratch build) | CC0 1.0 (project original) | `scratch/build_indian_heavy_truck.py` |
| `indian/in_*.glb`, `indian/hdr_motorbike_01.glb` (31 models) | Bus Simulator India Traffic Cars | VillanuevaJonatan32621 / vj32621 | CC-BY 4.0 (**upstream caveat**: verify commercial-game rip status before public redistribution) | https://sketchfab.com/3d-models/bus-simulator-india-traffic-cars-a0c72a6277bf4301bb3e5db4ccb194b6 |

Modifications made during import: detached & re-linked atlas textures, dropped unseen interior sub-meshes & decimated Scania Touring 2026 (`463,971` -> `184,578` tris) and TATA Truck (`49,986` -> `18,054` tris), split wheel nodes for runtime spin/steer (`tuktuk_nirmal`, `scania_touring_2026`, `in_motorbike_*`, `in_ev_*`, `in_emergency_*`), posed `rider_propshop.glb` Mixamo armature into a seated riding posture and baked static.
