#if UNITY_EDITOR
using System.Collections.Generic;
using System.IO;
using Unity.AI.Navigation;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.AI;
using WarehouseBots.Pathfinding;
using WarehouseBots.Robots;
using WarehouseBots.UI;
using WarehouseBots.World;

namespace WarehouseBots.EditorTools
{
    /// <summary>
    /// Construye automáticamente la escena "Almacén Inteligente".
    /// Menú: Tools → Almacén → Crear escena
    /// </summary>
    public static class WarehouseSceneBuilder
    {
        // Plano del almacén (1 carácter = 1 m). Fila 0 = norte.
        // Todos los pasillos miden 2 m: con 1 m el NavMesh los elimina (radio del agente 0,5 m a cada lado).
        //  # estantería/pared   . piso   R robot+dock   K estación de empaque
        //  P punto de recogida  w charco inicial (centro)   D puerta (centro)   A robot A*
        private static readonly string[] Map =
        {
            "############################",
            "#..........................#",
            "#.R...............P........#",
            "#......##..##..##..##....P.#",
            "#......##..##..##..##......#",
            "#........P.................#",
            "#.......................K..#",
            "#......##..##..##..##......#",
            "#......##..##..##..##......#",
            "#............P.............#",
            "#..........................#",
            "###...################...###",
            "###.w.################.D.###",
            "###...################...###",
            "#.........P................#",
            "#....R..................R..#",
            "#.A....##..##..##..##......#",
            "#......##..##..##..##......#",
            "#.P..............P.........#",
            "#..........................#",
            "#......##..##..##..##......#",
            "#......##..##..##..##......#",
            "#........P....K..........K.#",
            "#..........................#",
            "############################",
        };

        private const string Root = "Assets/Almacen";
        private const float ShelfHeight = 2f;

        private static int W => Map[0].Length;
        private static int H => Map.Length;

        [MenuItem("Tools/Almacén/Crear escena")]
        public static void Build()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;

            int floorLayer = EnsureLayer("Floor");
            int obstacleLayer = EnsureLayer("Obstacle");
            int spillLayer = EnsureLayer("Spill");
            int wetArea = EnsureWetArea();

            EnsureFolder(Root);
            EnsureFolder(Root + "/Materials");
            EnsureFolder(Root + "/Prefabs");

            // ---------------- Materiales ----------------
            Material matFloor = Mat("Piso", new Color(0.78f, 0.78f, 0.80f));
            Material matShelf = Mat("Estanteria", new Color(0.33f, 0.28f, 0.24f));
            Material matWall = Mat("Pared", new Color(0.22f, 0.22f, 0.25f));
            Material matRobot = Mat("Robot", new Color(0.95f, 0.55f, 0.10f));
            Material matAStar = Mat("RobotAStar", new Color(0.15f, 0.65f, 0.30f));
            Material matCargo = Mat("Carga", new Color(0.85f, 0.70f, 0.45f));
            Material matLight = Mat("LuzEstado", Color.gray);
            Material matPack = Mat("Empaque", new Color(0.20f, 0.70f, 0.35f));
            Material matDock = Mat("Dock", new Color(0.30f, 0.45f, 0.85f));
            Material matDoor = Mat("Puerta", new Color(0.80f, 0.15f, 0.15f));
            Material matSpill = Mat("Charco", new Color(0.25f, 0.55f, 1.00f));
            Material matPickup = Mat("Recogida", new Color(1.00f, 0.85f, 0.20f));
            Material matLine = LineMat();

            // ---------------- Escena nueva ----------------
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

            Camera cam = Camera.main;
            cam.transform.position = new Vector3(0f, 30f, 0f);
            cam.transform.rotation = Quaternion.Euler(90f, 0f, 0f);
            cam.orthographic = true;
            cam.orthographicSize = H / 2f + 1.5f;
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0.08f, 0.08f, 0.10f);

            // ---------------- Piso ----------------
            GameObject floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
            floor.name = "Piso";
            floor.transform.localScale = new Vector3(W / 10f, 1f, H / 10f);
            floor.layer = floorLayer;
            floor.GetComponent<Renderer>().sharedMaterial = matFloor;

            // ---------------- Estanterías y paredes (agrupando tramos horizontales) ----------------
            var shelves = new GameObject("Estanterias");
            for (int y = 0; y < H; y++)
            {
                int x = 0;
                while (x < W)
                {
                    if (Map[y][x] != '#') { x++; continue; }
                    int start = x;
                    while (x < W && Map[y][x] == '#') x++;
                    int len = x - start;
                    bool border = y == 0 || y == H - 1 || start == 0 || x == W;
                    GameObject c = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    c.name = border ? "Pared" : "Estanteria";
                    c.transform.SetParent(shelves.transform);
                    Vector3 a = Cell(start, y), b = Cell(x - 1, y);
                    c.transform.position = (a + b) / 2f + Vector3.up * ShelfHeight / 2f;
                    c.transform.localScale = new Vector3(len, ShelfHeight, 1f);
                    c.layer = obstacleLayer;
                    c.isStatic = true;
                    c.GetComponent<Renderer>().sharedMaterial = border ? matWall : matShelf;
                }
            }

            // ---------------- Prefab de charco ----------------
            GameObject spillPrefab = CreateSpillPrefab(spillLayer, wetArea, matSpill);

            // Charco permanente en el paso corto (para demostrar el pedido frágil)
            Vector2Int wCell = Find('w')[0];
            GameObject fixedSpill = (GameObject)PrefabUtility.InstantiatePrefab(spillPrefab);
            fixedSpill.name = "Charco (permanente)";
            fixedSpill.transform.position = Cell(wCell.x, wCell.y);

            // ---------------- NavMeshSurface ----------------
            var navGo = new GameObject("NavMesh");
            var surface = navGo.AddComponent<NavMeshSurface>();
            surface.collectObjects = CollectObjects.All;
            surface.layerMask = (1 << floorLayer) | (1 << obstacleLayer) | (1 << spillLayer);
            surface.overrideVoxelSize = true;
            surface.voxelSize = 0.1f;

            // ---------------- Grilla A* ----------------
            var gridGo = new GameObject("AStarGrid");
            var grid = gridGo.AddComponent<PathGrid>();
            grid.gridWorldSize = new Vector2(W, H);
            grid.nodeSize = 1f;
            grid.obstacleMask = 1 << obstacleLayer;
            grid.spillMask = 1 << spillLayer;
            grid.allowDiagonals = true;
            var aStar = gridGo.AddComponent<AStarPathfinder>();

            // ---------------- Puerta ----------------
            Vector2Int dCell = Find('D')[0];
            GameObject door = CreateDoor(dCell, obstacleLayer, matDoor, grid);

            // ---------------- Docks, robots ----------------
            var robotsParent = new GameObject("Robots");
            var robots = new List<DeliveryRobot>();
            int i = 1;
            foreach (Vector2Int rc in Find('R'))
            {
                Vector3 p = Cell(rc.x, rc.y);
                GameObject dock = Marker($"Dock{i}", p, new Vector3(0.9f, 0.04f, 0.9f), matDock);
                dock.transform.SetParent(robotsParent.transform);
                robots.Add(CreateRobot($"Robot{i}", p, dock.transform, matRobot, matCargo, matLight, matLine, robotsParent.transform));
                i++;
            }

            // ---------------- Estaciones de empaque y puntos de recogida ----------------
            var stationsParent = new GameObject("Estaciones");
            var packing = new List<Transform>();
            i = 1;
            foreach (Vector2Int k in Find('K'))
            {
                GameObject s = Marker($"Empaque{i++}", Cell(k.x, k.y), new Vector3(1.6f, 0.05f, 1.6f), matPack);
                s.transform.SetParent(stationsParent.transform);
                packing.Add(s.transform);
            }
            var pickups = new List<Transform>();
            i = 1;
            foreach (Vector2Int pc in Find('P'))
            {
                GameObject s = Marker($"Recogida{i++}", Cell(pc.x, pc.y), new Vector3(0.5f, 0.03f, 0.5f), matPickup);
                s.transform.SetParent(stationsParent.transform);
                pickups.Add(s.transform);
            }

            // ---------------- Robot A* (comparación) ----------------
            Vector2Int aCell = Find('A')[0];
            GameObject aBot = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            aBot.name = "RobotAStar";
            Object.DestroyImmediate(aBot.GetComponent<Collider>());
            aBot.transform.position = Cell(aCell.x, aCell.y) + Vector3.up * 0.5f;
            aBot.transform.localScale = new Vector3(0.7f, 0.5f, 0.7f);
            aBot.GetComponent<Renderer>().sharedMaterial = matAStar;
            var follower = aBot.AddComponent<AStarFollower>();
            follower.pathfinder = aStar;
            follower.target = robots.Count > 0 ? robots[0].transform : null;
            follower.speed = 3f;
            follower.obstacleMask = 1 << obstacleLayer;

            // ---------------- Dispatcher, charcos, HUD ----------------
            var dispGo = new GameObject("OrderDispatcher");
            var disp = dispGo.AddComponent<OrderDispatcher>();
            disp.cam = cam;
            disp.floorMask = 1 << floorLayer;
            disp.robots = robots.ToArray();
            disp.packingStations = packing.ToArray();
            disp.shelfPickupPoints = pickups.ToArray();

            var spillGo = new GameObject("SpillManager");
            var spills = spillGo.AddComponent<SpillManager>();
            spills.surface = surface;
            spills.aStarGrid = grid;
            spills.spillPrefab = spillPrefab;
            spills.areaCenter = Vector3.zero;
            spills.areaSize = new Vector3(W - 4, 0f, H - 4);

            var hudGo = new GameObject("WarehouseHUD");
            var hud = hudGo.AddComponent<WarehouseHUD>();
            hud.dispatcher = disp;
            hud.spills = spills;
            hud.doors = new[] { door.GetComponent<AutomaticDoor>() };
            hud.aStar = aStar;

            // ---------------- Hornear NavMesh y guardar ----------------
            surface.BuildNavMesh();
            string navPath = Root + "/NavMesh_Almacen.asset";
            AssetDatabase.DeleteAsset(navPath);
            if (surface.navMeshData != null)
            {
                AssetDatabase.CreateAsset(surface.navMeshData, navPath);
            }

            EnsureFolder("Assets/Scenes");
            string scenePath = "Assets/Scenes/Almacen.unity";
            EditorSceneManager.SaveScene(scene, scenePath);
            AddToBuildSettings(scenePath);
            AssetDatabase.SaveAssets();

            Debug.Log("<b>Almacén Inteligente</b> creado en " + scenePath +
                      ". Presiona Play. Clic izq: pedido · Clic der: frágil · D: puertas · S: charco · A: automáticos");
            EditorUtility.DisplayDialog("Almacén Inteligente",
                "Escena creada y NavMesh horneado.\n\nPresiona Play.\n\nClic izquierdo: pedido\nClic derecho: pedido frágil\nD: puertas · S: charco · A: pedidos automáticos",
                "OK");
        }

        // =====================================================================
        private static DeliveryRobot CreateRobot(string name, Vector3 pos, Transform dock,
            Material body, Material cargo, Material light, Material line, Transform parent)
        {
            // Raíz sin escala (el NavMeshAgent escala radio/altura con el transform)
            var r = new GameObject(name);
            r.transform.SetParent(parent);
            r.transform.position = pos;

            GameObject bodyGo = GameObject.CreatePrimitive(PrimitiveType.Capsule);
            bodyGo.name = "Cuerpo";
            Object.DestroyImmediate(bodyGo.GetComponent<Collider>()); // sin física: los separa el NavMeshAgent
            bodyGo.transform.SetParent(r.transform, false);
            bodyGo.transform.localPosition = new Vector3(0f, 0.5f, 0f);
            bodyGo.transform.localScale = new Vector3(0.7f, 0.5f, 0.7f);
            bodyGo.GetComponent<Renderer>().sharedMaterial = body;

            var agent = r.AddComponent<NavMeshAgent>();
            agent.radius = 0.4f;
            agent.height = 1.2f;
            agent.baseOffset = 0f;
            agent.speed = 3.5f;
            agent.angularSpeed = 540f;
            agent.acceleration = 14f;
            agent.stoppingDistance = 0.3f;

            GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
            box.name = "Carga";
            Object.DestroyImmediate(box.GetComponent<Collider>());
            box.transform.SetParent(r.transform, false);
            box.transform.localPosition = new Vector3(0f, 1.45f, 0f);
            box.transform.localScale = new Vector3(0.5f, 0.4f, 0.5f);
            box.GetComponent<Renderer>().sharedMaterial = cargo;
            box.SetActive(false);

            GameObject lamp = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            lamp.name = "LuzEstado";
            Object.DestroyImmediate(lamp.GetComponent<Collider>());
            lamp.transform.SetParent(r.transform, false);
            lamp.transform.localPosition = new Vector3(0f, 1.05f, 0f);
            lamp.transform.localScale = new Vector3(0.3f, 0.3f, 0.3f);
            lamp.GetComponent<Renderer>().sharedMaterial = light;

            var lr = r.AddComponent<LineRenderer>();
            lr.sharedMaterial = line;
            lr.widthMultiplier = 0.12f;
            lr.positionCount = 0;
            lr.useWorldSpace = true;
            lr.startColor = lr.endColor = body.color;

            var robot = r.AddComponent<DeliveryRobot>();
            robot.dock = dock;
            robot.pathLine = lr;
            robot.cargoVisual = box;
            robot.statusLight = lamp.GetComponent<Renderer>();
            return robot;
        }

        private static GameObject CreateDoor(Vector2Int c, int obstacleLayer, Material mat, PathGrid grid)
        {
            // ancho del hueco: celdas libres contiguas en la fila
            int left = c.x, right = c.x;
            while (left - 1 >= 0 && Map[c.y][left - 1] != '#') left--;
            while (right + 1 < W && Map[c.y][right + 1] != '#') right++;
            int width = right - left + 1;

            var door = new GameObject("Puerta");
            door.layer = obstacleLayer;
            door.transform.position = (Cell(left, c.y) + Cell(right, c.y)) / 2f;

            var col = door.AddComponent<BoxCollider>();
            col.size = new Vector3(width, 2.5f, 0.4f);
            col.center = new Vector3(0f, 1.25f, 0f);

            var obs = door.AddComponent<NavMeshObstacle>();
            obs.shape = NavMeshObstacleShape.Box;
            obs.size = col.size;
            obs.center = col.center;
            obs.carving = true;

            var mod = door.AddComponent<NavMeshModifier>();
            mod.ignoreFromBuild = true; // la puerta NO se hornea: la bloquea el carving

            GameObject panel = GameObject.CreatePrimitive(PrimitiveType.Cube);
            panel.name = "Panel";
            Object.DestroyImmediate(panel.GetComponent<Collider>());
            panel.transform.SetParent(door.transform, false);
            panel.transform.localPosition = col.center;
            panel.transform.localScale = col.size;
            panel.GetComponent<Renderer>().sharedMaterial = mat;

            var ad = door.AddComponent<AutomaticDoor>();
            ad.panel = panel.transform;
            ad.openOffset = new Vector3(0f, -2.4f, 0f); // baja hacia el piso al abrirse
            ad.aStarGrid = grid;
            ad.startClosed = false;
            return door;
        }

        private static GameObject CreateSpillPrefab(int spillLayer, int wetArea, Material mat)
        {
            var go = new GameObject("Charco");
            go.layer = spillLayer;

            var col = go.AddComponent<BoxCollider>();
            col.isTrigger = true;
            col.size = new Vector3(3f, 0.5f, 3f);
            col.center = new Vector3(0f, 0.25f, 0f);

            var vol = go.AddComponent<NavMeshModifierVolume>();
            vol.size = new Vector3(3f, 1f, 3f);
            vol.center = new Vector3(0f, 0.5f, 0f);
            vol.area = Mathf.Max(0, wetArea);

            GameObject visual = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            visual.name = "Visual";
            Object.DestroyImmediate(visual.GetComponent<Collider>());
            visual.transform.SetParent(go.transform, false);
            visual.transform.localPosition = new Vector3(0f, 0.02f, 0f);
            visual.transform.localScale = new Vector3(2.8f, 0.01f, 2.8f);
            visual.GetComponent<Renderer>().sharedMaterial = mat;
            visual.AddComponent<NavMeshModifier>().ignoreFromBuild = true;

            string path = Root + "/Prefabs/Charco.prefab";
            GameObject prefab = PrefabUtility.SaveAsPrefabAsset(go, path);
            Object.DestroyImmediate(go);
            return prefab;
        }

        // =====================================================================
        private static Vector3 Cell(int x, int y)
        {
            return new Vector3(-W / 2f + 0.5f + x, 0f, H / 2f - 0.5f - y);
        }

        private static List<Vector2Int> Find(char ch)
        {
            var list = new List<Vector2Int>();
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++)
                    if (Map[y][x] == ch) list.Add(new Vector2Int(x, y));
            return list;
        }

        private static GameObject Marker(string name, Vector3 pos, Vector3 scale, Material mat)
        {
            GameObject m = GameObject.CreatePrimitive(PrimitiveType.Cube);
            m.name = name;
            Object.DestroyImmediate(m.GetComponent<Collider>());
            m.transform.position = pos + Vector3.up * scale.y / 2f;
            m.transform.localScale = scale;
            m.GetComponent<Renderer>().sharedMaterial = mat;
            return m;
        }

        private static Material Mat(string name, Color color)
        {
            string path = $"{Root}/Materials/{name}.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (existing != null) { existing.color = color; return existing; }

            Shader sh = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            var m = new Material(sh) { color = color };
            if (m.HasProperty("_BaseColor")) m.SetColor("_BaseColor", color);
            AssetDatabase.CreateAsset(m, path);
            return m;
        }

        private static Material LineMat()
        {
            string path = Root + "/Materials/Linea.mat";
            var existing = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (existing != null) return existing;
            Shader sh = Shader.Find("Sprites/Default") ?? Shader.Find("Universal Render Pipeline/Unlit");
            var m = new Material(sh);
            AssetDatabase.CreateAsset(m, path);
            return m;
        }

        private static void EnsureFolder(string path)
        {
            if (AssetDatabase.IsValidFolder(path)) return;
            string parent = Path.GetDirectoryName(path).Replace('\\', '/');
            EnsureFolder(parent);
            AssetDatabase.CreateFolder(parent, Path.GetFileName(path));
        }

        private static int EnsureLayer(string name)
        {
            int existing = LayerMask.NameToLayer(name);
            if (existing >= 0) return existing;

            var tagManager = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
            SerializedProperty layers = tagManager.FindProperty("layers");
            for (int i = 8; i < layers.arraySize; i++)
            {
                SerializedProperty sp = layers.GetArrayElementAtIndex(i);
                if (string.IsNullOrEmpty(sp.stringValue))
                {
                    sp.stringValue = name;
                    tagManager.ApplyModifiedProperties();
                    return i;
                }
            }
            Debug.LogError("No hay capas libres para " + name);
            return 0;
        }

        private static int EnsureWetArea()
        {
            int area = NavMesh.GetAreaFromName("Wet");
            if (area >= 0) return area;

            Object settings = Unsupported.GetSerializedAssetInterfaceSingleton("NavMeshProjectSettings");
            var so = new SerializedObject(settings);
            SerializedProperty areas = so.FindProperty("areas");
            for (int i = 3; i < areas.arraySize; i++)
            {
                SerializedProperty a = areas.GetArrayElementAtIndex(i);
                SerializedProperty n = a.FindPropertyRelative("name");
                if (string.IsNullOrEmpty(n.stringValue))
                {
                    n.stringValue = "Wet";
                    a.FindPropertyRelative("cost").floatValue = 2f;
                    so.ApplyModifiedProperties();
                    return i;
                }
            }
            Debug.LogError("No se pudo crear el área Wet. Créala en Window → AI → Navigation → Areas.");
            return -1;
        }

        private static void AddToBuildSettings(string scenePath)
        {
            var scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
            if (scenes.Exists(s => s.path == scenePath)) return;
            scenes.Insert(0, new EditorBuildSettingsScene(scenePath, true));
            EditorBuildSettings.scenes = scenes.ToArray();
        }
    }
}
#endif
