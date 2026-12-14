# KTH tank mesh source

The OBJ files derive from the `KTHTank World` prefab used by
`SMARCUnity/Assets/Scenes/KTHTank.unity`. Its principal mesh source is
`Runtime/Models/KTHTank/Test-Tank_CleanedModel-2.fbx` in SMaRC's
`SMARCAssets` checkout at `c498ccfcd78d79f68a06a40e9661b07da607de1d`.
The sibling [LICENSE](LICENSE) is the upstream MIT license.

Unity 6000.3.8f1 and Pipeline 1.1.0 supplied the prefab renderers,
imported vertices, normals, UVs and submesh indices. The exports combine
the renderers by architectural part and apply their prefab transforms.
OpenPLX assigns a corresponding material to each part. The ground comes
from the prefab's visual floor. The original workspace workbench and
monitors are authored in OpenPLX.

The export maps Unity X/Z/Y into AGX X/Y/Z. The alignment maps the
Unity inner wall ranges X −4.2217 to 4.7283 and Z −2.4771 to 2.4729 to
AGX X 0.10 to 8.90 and Y −2.40 to 2.40. Unity Y −1.5446 to 1.7284
maps to AGX Z 0.10 to 3.00. Normals use the inverse transpose of the
transform, and triangle winding follows the exported normals.
The cladding is cut around both existing AGX observation windows.
The model uses separate meshes for the roof and office glazing.
