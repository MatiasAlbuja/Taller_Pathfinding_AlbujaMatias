using UnityEngine;
using UnityEngine.AI;

namespace WarehouseBots.Robots
{
    /// <summary>
    /// Robot repartidor del almacén. Usa NavMeshAgent para el pathfinding.
    ///
    /// Máquina de estados:
    ///   Idle -> ToPickup -> Loading -> ToDropoff -> Unloading -> ToDock -> Idle
    ///   Blocked: el camino quedó cortado (puerta cerrada); espera y vuelve a intentar.
    ///
    /// Idea clave: el costo del área "Wet" (piso mojado) depende de la carga.
    /// Vacío, el robot cruza un charco si le ahorra camino; con un paquete frágil
    /// lo rodea aunque el desvío sea largo.
    /// </summary>
    [RequireComponent(typeof(NavMeshAgent))]
    public class DeliveryRobot : MonoBehaviour
    {
        public enum State { Idle, ToPickup, Loading, ToDropoff, Unloading, ToDock, Blocked }

        [Header("Base")]
        public Transform dock;
        public float loadTime = 1.2f;

        [Header("Costo del piso mojado según la carga")]
        public string wetAreaName = "Wet";
        public float wetCostEmpty = 2f;
        public float wetCostFragile = 20f;

        [Header("Bloqueos y atascos")]
        public float retryInterval = 1f;
        [Tooltip("Si lleva este tiempo bloqueado por una puerta, abandona el pedido y lo devuelve a la cola.")]
        public float maxBlockedTime = 8f;
        [Tooltip("Distancia a la que se considera que llegó si otro robot ocupa el punto exacto.")]
        public float arriveTolerance = 0.9f;
        [Tooltip("Segundos sin avanzar para considerarse atascado.")]
        public float stuckTime = 2.5f;

        /// <summary>Se dispara cuando el robot no puede completar un pedido (lo recibe el OrderDispatcher).</summary>
        public event System.Action<Order> OnOrderAborted;

        [Header("Visual")]
        public LineRenderer pathLine;     // dibuja el camino (opcional)
        public GameObject cargoVisual;    // caja encima del robot (opcional)
        public Renderer statusLight;      // luz de estado (opcional)

        public State CurrentState { get; private set; } = State.Idle;
        public Order CurrentOrder { get; private set; }
        public bool IsAvailable => (CurrentState == State.Idle || CurrentState == State.ToDock)
                                   && _agent != null && _agent.isOnNavMesh;
        public int DeliveredCount { get; private set; }

        private NavMeshAgent _agent;
        private int _wetArea = -1;
        private float _timer;
        private State _stateBeforeBlock;
        private Vector3 _currentTarget;
        private float _blockedTime;
        private float _stuckTimer;
        private Vector3 _lastPos;
        private int _stuckCount;

        private void Awake()
        {
            _agent = GetComponent<NavMeshAgent>();
            _wetArea = NavMesh.GetAreaFromName(wetAreaName);
            SetWetCost(wetCostEmpty);
            if (cargoVisual != null) cargoVisual.SetActive(false);
        }

        private void Start()
        {
            EnsureOnNavMesh();
        }

        /// <summary>
        /// Si el agente no quedó colocado sobre el NavMesh al iniciar (p. ej. el NavMesh se cargó después),
        /// lo busca en un radio de 3 m y lo "teletransporta" (Warp) al punto válido más cercano.
        /// </summary>
        private bool EnsureOnNavMesh()
        {
            if (_agent.isOnNavMesh) return true;
            if (NavMesh.SamplePosition(transform.position, out NavMeshHit hit, 3f, NavMesh.AllAreas) && _agent.Warp(hit.position))
            {
                WarehouseLog.Write($"{name}: no estaba sobre el NavMesh, se recolocó en {hit.position}");
                return true;
            }
            WarehouseLog.Write($"{name}: ERROR, no está sobre el NavMesh (posición {transform.position}). Hornea el NavMesh.");
            return false;
        }

        // ------------------------------------------------------------ API pública
        /// <summary>Asigna un pedido. Lo llama el OrderDispatcher.</summary>
        public void Assign(Order order)
        {
            CurrentOrder = order;
            SetWetCost(wetCostEmpty);
            WarehouseLog.Write($"{name}: pedido asignado, recoger en {order.pickup}, entregar en {order.dropoff}{(order.fragile ? " (frágil)" : "")}");
            GoTo(order.pickup, State.ToPickup);
        }

        /// <summary>Longitud real del camino por el NavMesh hasta un punto (-1 si no hay camino).</summary>
        public float PathLengthTo(Vector3 point, NavMeshPath reusablePath)
        {
            if (!NavMesh.CalculatePath(transform.position, point, _agent.areaMask, reusablePath)) return -1f;
            if (reusablePath.status != NavMeshPathStatus.PathComplete) return -1f;
            float d = 0f;
            Vector3[] c = reusablePath.corners;
            for (int i = 1; i < c.Length; i++) d += Vector3.Distance(c[i - 1], c[i]);
            return d;
        }

        // ------------------------------------------------------------ Ciclo
        private void Update()
        {
            _timer += Time.deltaTime;

            switch (CurrentState)
            {
                case State.ToPickup:
                    if (CheckBlocked()) break;
                    if (Arrived()) Enter(State.Loading);
                    else CheckStuck();
                    break;

                case State.Loading:
                    if (_timer >= loadTime)
                    {
                        if (cargoVisual != null) cargoVisual.SetActive(true);
                        // Con carga frágil el charco "cuesta" mucho más: A* elegirá otra ruta
                        SetWetCost(CurrentOrder.fragile ? wetCostFragile : wetCostEmpty);
                        GoTo(CurrentOrder.dropoff, State.ToDropoff);
                    }
                    break;

                case State.ToDropoff:
                    if (CheckBlocked()) break;
                    if (Arrived()) Enter(State.Unloading);
                    else CheckStuck();
                    break;

                case State.Unloading:
                    if (_timer >= loadTime)
                    {
                        if (cargoVisual != null) cargoVisual.SetActive(false);
                        DeliveredCount++;
                        CurrentOrder = null;
                        SetWetCost(wetCostEmpty);
                        if (dock != null) GoTo(dock.position, State.ToDock);
                        else Enter(State.Idle);
                    }
                    break;

                case State.ToDock:
                    if (CheckBlocked()) break;
                    if (Arrived()) Enter(State.Idle);
                    else CheckStuck();
                    break;

                case State.Blocked:
                    _blockedTime += Time.deltaTime;
                    // ¿Ya existe un camino completo? (la puerta se abrió)
                    if (!_agent.pathPending && _agent.pathStatus == NavMeshPathStatus.PathComplete)
                    {
                        Enter(_stateBeforeBlock, keepDestination: true);
                        break;
                    }
                    // Demasiado tiempo bloqueado: no se queda trabado para siempre
                    if (_blockedTime > maxBlockedTime)
                    {
                        GiveUp();
                        break;
                    }
                    if (_timer >= retryInterval)
                    {
                        _timer = 0f;
                        _agent.SetDestination(_currentTarget); // reintento
                    }
                    break;
            }

            DrawPath();
        }

        // ------------------------------------------------------------ Utilidades
        private void GoTo(Vector3 target, State state)
        {
            _currentTarget = target;
            if (NavMesh.SamplePosition(target, out NavMeshHit hit, 2f, NavMesh.AllAreas))
                _currentTarget = hit.position;
            _agent.isStopped = false;
            if (!EnsureOnNavMesh() || !_agent.SetDestination(_currentTarget))
                WarehouseLog.Write($"{name}: SetDestination FALLÓ hacia {_currentTarget}");
            Enter(state, keepDestination: true);
        }

        private void Enter(State next, bool keepDestination = false)
        {
            if (next != CurrentState) WarehouseLog.Write($"{name}: {CurrentState} -> {next}");
            CurrentState = next;
            _timer = 0f;
            _stuckTimer = 0f;
            _stuckCount = 0;
            _lastPos = transform.position;
            if (!keepDestination && (next == State.Loading || next == State.Unloading || next == State.Idle))
                _agent.ResetPath();
            UpdateStatusLight();
        }

        /// <summary>
        /// Si una puerta cerrada (NavMeshObstacle con Carve) corta el camino, el agente obtiene
        /// un camino parcial. En ese caso el robot se detiene y reintenta cada segundo.
        /// </summary>
        private bool CheckBlocked()
        {
            if (_agent.pathPending) return false;
            if (_agent.pathStatus == NavMeshPathStatus.PathComplete) return false;

            // El agente sigue avanzando hasta el punto alcanzable más cercano mientras espera
            _stateBeforeBlock = CurrentState;
            WarehouseLog.Write($"{name}: {CurrentState} -> Blocked (pathStatus = {_agent.pathStatus})");
            CurrentState = State.Blocked;
            _timer = 0f;
            _blockedTime = 0f;
            UpdateStatusLight();
            return true;
        }

        private bool Arrived()
        {
            if (_agent.pathPending) return false;
            float remaining = _agent.remainingDistance;
            if (remaining <= _agent.stoppingDistance + 0.05f) return true;
            // Otro robot ocupa el punto exacto (p. ej. la misma estación): basta con estar muy cerca y quieto
            return remaining <= arriveTolerance && _agent.velocity.sqrMagnitude < 0.04f;
        }

        /// <summary>
        /// Detecta si el robot no avanza (empujado por otros agentes, esquina, etc.).
        /// 1.º intento: recalcula la ruta. 2.º intento: si está cerca, da por llegado; si no, abandona.
        /// </summary>
        private void CheckStuck()
        {
            if (_agent.pathPending) return;
            _stuckTimer += Time.deltaTime;
            if (_stuckTimer < stuckTime) return;

            bool moved = (transform.position - _lastPos).sqrMagnitude > 0.25f; // más de 0.5 m
            _stuckTimer = 0f;
            _lastPos = transform.position;
            if (moved) { _stuckCount = 0; return; }

            _stuckCount++;
            WarehouseLog.Write($"{name}: atascado en {CurrentState} (intento {_stuckCount}, faltan {_agent.remainingDistance:F1} m, onNavMesh = {_agent.isOnNavMesh})");
            if (_stuckCount == 1)
            {
                _agent.SetDestination(_currentTarget); // reintento
                return;
            }

            if (_agent.remainingDistance <= 2f)
            {
                // Lo suficientemente cerca: se considera que llegó
                if (CurrentState == State.ToPickup) Enter(State.Loading);
                else if (CurrentState == State.ToDropoff) Enter(State.Unloading);
                else Enter(State.Idle);
            }
            else
            {
                GiveUp();
            }
        }

        /// <summary>
        /// Abandona la tarea actual. Si todavía no cargó el paquete, el pedido vuelve a la cola;
        /// si ya lo lleva, lo entrega en la estación (se considera entregado) para no perderlo.
        /// </summary>
        private void GiveUp()
        {
            State from = CurrentState == State.Blocked ? _stateBeforeBlock : CurrentState;
            if (from == State.ToPickup && CurrentOrder != null)
            {
                Order o = CurrentOrder;
                CurrentOrder = null;
                OnOrderAborted?.Invoke(o);
                if (dock != null) GoTo(dock.position, State.ToDock); else Enter(State.Idle);
            }
            else if (from == State.ToDropoff)
            {
                // Reintenta la entrega desde cero (otra ruta) en lugar de quedarse trabado
                GoTo(CurrentOrder != null ? CurrentOrder.dropoff : _currentTarget, State.ToDropoff);
            }
            else
            {
                Enter(State.Idle);
            }
        }

        private void SetWetCost(float cost)
        {
            if (_wetArea >= 0) _agent.SetAreaCost(_wetArea, cost);
        }

        private void DrawPath()
        {
            if (pathLine == null) return;
            if (!_agent.hasPath) { pathLine.positionCount = 0; return; }
            Vector3[] c = _agent.path.corners;
            pathLine.positionCount = c.Length;
            for (int i = 0; i < c.Length; i++) pathLine.SetPosition(i, c[i] + Vector3.up * 0.05f);
        }

        private void UpdateStatusLight()
        {
            if (statusLight == null) return;
            Color c = CurrentState switch
            {
                State.Idle => Color.gray,
                State.ToPickup => Color.cyan,
                State.Loading => Color.yellow,
                State.ToDropoff => CurrentOrder != null && CurrentOrder.fragile ? new Color(1f, 0.4f, 0.8f) : Color.green,
                State.Unloading => Color.yellow,
                State.ToDock => Color.white,
                State.Blocked => Color.red,
                _ => Color.gray,
            };
            statusLight.material.color = c;
        }
    }
}
