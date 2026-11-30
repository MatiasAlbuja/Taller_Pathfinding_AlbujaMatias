using UnityEngine;
using UnityEngine.AI;
using WarehouseBots.Pathfinding;

namespace WarehouseBots.World
{
    /// <summary>
    /// Puerta cortafuegos del almacén que se cierra y abre cada cierto tiempo
    /// (o con la tecla asignada en el HUD). Usa NavMeshObstacle con "Carve":
    /// al cerrarse, abre un hueco en el NavMesh SIN tener que rehornear todo,
    /// y los NavMeshAgent recalculan su ruta automáticamente.
    /// También avisa a la grilla del A* propio para que refresque solo esa zona.
    /// </summary>
    [RequireComponent(typeof(NavMeshObstacle))]
    public class AutomaticDoor : MonoBehaviour
    {
        public Transform panel;              // malla visual que se desliza
        public Vector3 openOffset = new Vector3(0f, 2.2f, 0f);
        public float slideSpeed = 4f;
        public bool startClosed = false;

        [Header("Ciclo automático")]
        public bool autoToggle = true;
        public float openTime = 10f;
        public float closedTime = 6f;

        [Header("A* propio")]
        public PathGrid aStarGrid;

        public bool IsClosed { get; private set; }

        private NavMeshObstacle _obstacle;
        private Collider _blockingCollider;
        private Vector3 _closedPos;
        private float _timer;

        private void Awake()
        {
            _obstacle = GetComponent<NavMeshObstacle>();
            _obstacle.carving = true;
            _obstacle.carveOnlyStationary = false;   // tallar apenas cambia, sin esperar
            _blockingCollider = GetComponent<Collider>();
            if (panel != null) _closedPos = panel.localPosition;
            SetClosed(startClosed);
        }

        private void Update()
        {
            if (autoToggle)
            {
                _timer += Time.deltaTime;
                if (_timer >= (IsClosed ? closedTime : openTime)) Toggle();
            }

            if (panel != null)
            {
                Vector3 target = IsClosed ? _closedPos : _closedPos + openOffset;
                panel.localPosition = Vector3.MoveTowards(panel.localPosition, target, slideSpeed * Time.deltaTime);
            }
        }

        public void Toggle() => SetClosed(!IsClosed);

        public void SetClosed(bool closed)
        {
            IsClosed = closed;
            _timer = 0f;
            _obstacle.enabled = closed;                       // carve on/off
            if (_blockingCollider != null) _blockingCollider.enabled = closed; // para Physics (A* y robots A*)
            if (aStarGrid != null && _blockingCollider != null)
            {
                Bounds b = _blockingCollider.bounds;
                b.Expand(1f);
                aStarGrid.RefreshArea(b);
            }
        }
    }
}
