using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

namespace WarehouseBots.Robots
{
    /// <summary>Pedido: recoger en una estantería y entregar en una estación de empaque.</summary>
    public class Order
    {
        public Vector3 pickup;
        public Vector3 dropoff;
        public bool fragile;
        public float createdAt;
        public bool logged;

        public Order(Vector3 pickup, Vector3 dropoff, bool fragile)
        {
            createdAt = Time.time;
            this.pickup = pickup;
            this.dropoff = dropoff;
            this.fragile = fragile;
        }
    }

    /// <summary>
    /// Crea pedidos y elige qué robot los atiende.
    ///  - Clic izquierdo sobre el piso: pedido normal en ese punto.
    ///  - Clic derecho: pedido FRÁGIL (el robot evitará los charcos al volver cargado).
    ///  - Opcional: pedidos automáticos cada N segundos.
    ///
    /// Asignación: entre los robots libres se elige el de MENOR LONGITUD DE CAMINO por el NavMesh
    /// (no el más cercano en línea recta, que puede estar detrás de una estantería).
    /// </summary>
    public class OrderDispatcher : MonoBehaviour
    {
        public Camera cam;
        public LayerMask floorMask;
        public DeliveryRobot[] robots;
        public Transform[] packingStations;

        [Header("Pedidos automáticos")]
        public bool autoOrders = false;
        public float autoInterval = 4f;
        public Transform[] shelfPickupPoints;
        [Range(0f, 1f)] public float fragileChance = 0.3f;

        [Header("Feedback")]
        public GameObject orderMarkerPrefab;

        public int PendingCount => _queue.Count;

        private readonly List<Order> _queue = new List<Order>();
        private NavMeshPath _path;
        private float _autoTimer;

        private void Start()
        {
            foreach (DeliveryRobot r in robots)
                if (r != null) WarehouseLog.Write($"{r.name} en {r.transform.position}, sobre NavMesh: {r.GetComponent<NavMeshAgent>().isOnNavMesh}");
        }

        private void Awake()
        {
            _path = new NavMeshPath();
            if (cam == null) cam = Camera.main;
            // Si un robot abandona un pedido, vuelve al final de la cola
            foreach (DeliveryRobot r in robots)
                if (r != null) r.OnOrderAborted += o => _queue.Add(o);
        }

        private void Update()
        {
            HandleClicks();

            if (autoOrders && shelfPickupPoints != null && shelfPickupPoints.Length > 0)
            {
                _autoTimer += Time.deltaTime;
                if (_autoTimer >= autoInterval)
                {
                    _autoTimer = 0f;
                    Transform shelf = shelfPickupPoints[Random.Range(0, shelfPickupPoints.Length)];
                    CreateOrder(shelf.position, Random.value < fragileChance);
                }
            }

            TryAssign();
        }

        private void HandleClicks()
        {
            bool left, right;
            Vector2 mousePos;
#if ENABLE_INPUT_SYSTEM
            if (Mouse.current == null) return;
            left = Mouse.current.leftButton.wasPressedThisFrame;
            right = Mouse.current.rightButton.wasPressedThisFrame;
            mousePos = Mouse.current.position.ReadValue();
#else
            left = Input.GetMouseButtonDown(0);
            right = Input.GetMouseButtonDown(1);
            mousePos = Input.mousePosition;
#endif
            if (!left && !right) return;

            Ray ray = cam.ScreenPointToRay(mousePos);
            if (!Physics.Raycast(ray, out RaycastHit hit, 200f, floorMask))
            {
                WarehouseLog.Write($"Clic en pantalla {mousePos}: el rayo NO tocó el piso");
                return;
            }

            // Solo se aceptan puntos que estén sobre (o muy cerca de) el NavMesh
            if (NavMesh.SamplePosition(hit.point, out NavMeshHit navHit, 1.5f, NavMesh.AllAreas))
            {
                WarehouseLog.Write($"Clic en piso {hit.point} -> pedido en {navHit.position}{(right ? " (frágil)" : "")}");
                CreateOrder(navHit.position, fragile: right);
            }
            else
            {
                WarehouseLog.Write($"Clic en piso {hit.point}: no hay NavMesh cerca (¿estantería?)");
            }
        }

        public void CreateOrder(Vector3 pickup, bool fragile)
        {
            if (packingStations == null || packingStations.Length == 0) return;
            Vector3 drop = NearestStation(pickup);
            _queue.Add(new Order(pickup, drop, fragile));
            if (orderMarkerPrefab != null) Destroy(Instantiate(orderMarkerPrefab, pickup, Quaternion.identity), 3f);
        }

        /// <summary>Estación de empaque con el camino más corto (por el NavMesh) desde el punto de recogida.</summary>
        private Vector3 NearestStation(Vector3 pickup)
        {
            Vector3 best = packingStations[0].position;
            float bestLen = float.MaxValue;
            foreach (Transform st in packingStations)
            {
                if (st == null) continue;
                if (!NavMesh.CalculatePath(pickup, st.position, NavMesh.AllAreas, _path)) continue;
                if (_path.status != NavMeshPathStatus.PathComplete) continue;
                float len = 0f;
                Vector3[] c = _path.corners;
                for (int i = 1; i < c.Length; i++) len += Vector3.Distance(c[i - 1], c[i]);
                if (len < bestLen) { bestLen = len; best = st.position; }
            }
            return best;
        }

        /// <summary>
        /// Recorre la cola en orden y asigna el primer pedido que algún robot libre pueda alcanzar.
        /// Un pedido inalcanzable NO bloquea a los demás; si nadie lo alcanza en 20 s, se descarta.
        /// </summary>
        private void TryAssign()
        {
            for (int i = 0; i < _queue.Count; i++)
            {
                Order order = _queue[i];

                DeliveryRobot best = null;
                float bestLength = float.MaxValue;
                bool anyFree = false;
                foreach (DeliveryRobot r in robots)
                {
                    if (r == null || !r.IsAvailable) continue;
                    anyFree = true;
                    float len = r.PathLengthTo(order.pickup, _path);
                    if (!order.logged) WarehouseLog.Write($"   {r.name}: camino a {order.pickup} = {(len < 0 ? "SIN CAMINO" : len.ToString("F1") + " m")}");
                    if (len >= 0f && len < bestLength)
                    {
                        bestLength = len;
                        best = r;
                    }
                }

                if (!anyFree) return; // no hay robots libres: esperar
                order.logged = true;

                if (best != null)
                {
                    _queue.RemoveAt(i);
                    best.Assign(order);
                    return; // un pedido por frame es suficiente
                }

                if (Time.time - order.createdAt > 20f)
                {
                    WarehouseLog.Write("Pedido descartado: ningún robot puede llegar a " + order.pickup);
                    _queue.RemoveAt(i);
                    i--;
                }
            }
        }
    }
}
