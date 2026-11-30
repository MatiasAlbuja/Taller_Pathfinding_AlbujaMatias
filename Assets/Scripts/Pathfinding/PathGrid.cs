using System.Collections.Generic;
using UnityEngine;

namespace WarehouseBots.Pathfinding
{
    /// <summary>
    /// Nodo de la cuadrícula. Guarda si es caminable, su costo de terreno
    /// y los valores g/h que usa A*.
    /// </summary>
    public class GridNode
    {
        public readonly int x;
        public readonly int y;
        public Vector3 worldPosition;
        public bool walkable;
        public float terrainCost = 1f;   // 1 = normal, >1 = zona penalizada (piso mojado)

        // Datos de búsqueda (se reinician en cada búsqueda)
        public float gCost;
        public float hCost;
        public GridNode parent;
        public int heapIndex;
        public int searchId;             // evita limpiar toda la grilla en cada búsqueda

        public float FCost => gCost + hCost;

        public GridNode(int x, int y, Vector3 worldPosition, bool walkable)
        {
            this.x = x;
            this.y = y;
            this.worldPosition = worldPosition;
            this.walkable = walkable;
        }
    }

    /// <summary>
    /// Discretiza el piso del almacén en una cuadrícula de nodos.
    /// Estanterías y paredes se detectan con Physics.CheckBox sobre la capa "Obstacle"
    /// y los charcos (capa "Spill") aumentan el costo del nodo:
    /// el robot prefiere rodear el piso mojado para no patinar.
    /// </summary>
    public class PathGrid : MonoBehaviour
    {
        [Header("Tamaño del área (en unidades de mundo)")]
        public Vector2 gridWorldSize = new Vector2(30f, 30f);
        [Min(0.1f)] public float nodeSize = 1f;

        [Header("Detección")]
        public LayerMask obstacleMask;
        public LayerMask spillMask;
        [Tooltip("Costo de un nodo con piso mojado. El robot lo evita si hay otra ruta razonable.")]
        public float spillCost = 5f;
        [Tooltip("Permitir movimiento diagonal (8 vecinos) en lugar de 4.")]
        public bool allowDiagonals = true;

        [Header("Depuración")]
        public bool drawGizmos = true;
        [HideInInspector] public List<GridNode> lastPath;

        private GridNode[,] _grid;
        private int _sizeX;
        private int _sizeY;

        public int MaxSize => _sizeX * _sizeY;
        public int SizeX => _sizeX;
        public int SizeY => _sizeY;

        private void Awake()
        {
            BuildGrid();
        }

        /// <summary>Construye (o reconstruye) toda la grilla. Llamar cuando el almacén cambie.</summary>
        public void BuildGrid()
        {
            _sizeX = Mathf.RoundToInt(gridWorldSize.x / nodeSize);
            _sizeY = Mathf.RoundToInt(gridWorldSize.y / nodeSize);
            _grid = new GridNode[_sizeX, _sizeY];

            for (int x = 0; x < _sizeX; x++)
            {
                for (int y = 0; y < _sizeY; y++)
                {
                    Vector3 pos = NodeToWorld(x, y);
                    _grid[x, y] = new GridNode(x, y, pos, false);
                    EvaluateNode(_grid[x, y]);
                }
            }
        }

        /// <summary>Re-evalúa solo los nodos dentro de un área (más barato que BuildGrid).</summary>
        public void RefreshArea(Bounds area)
        {
            if (_grid == null) { BuildGrid(); return; }
            GridNode min = WorldToNode(area.min);
            GridNode max = WorldToNode(area.max);
            for (int x = min.x; x <= max.x; x++)
                for (int y = min.y; y <= max.y; y++)
                    EvaluateNode(_grid[x, y]);
        }

        private void EvaluateNode(GridNode node)
        {
            Vector3 half = new Vector3(nodeSize * 0.45f, 0.5f, nodeSize * 0.45f);
            Vector3 center = node.worldPosition + Vector3.up * 0.5f;
            node.walkable = !Physics.CheckBox(center, half, Quaternion.identity, obstacleMask, QueryTriggerInteraction.Ignore);
            bool wet = Physics.CheckBox(center, half, Quaternion.identity, spillMask, QueryTriggerInteraction.Collide);
            node.terrainCost = wet ? spillCost : 1f;
        }

        public Vector3 NodeToWorld(int x, int y)
        {
            Vector3 bottomLeft = transform.position
                                 - Vector3.right * gridWorldSize.x / 2f
                                 - Vector3.forward * gridWorldSize.y / 2f;
            return bottomLeft
                   + Vector3.right * (x * nodeSize + nodeSize / 2f)
                   + Vector3.forward * (y * nodeSize + nodeSize / 2f);
        }

        public GridNode WorldToNode(Vector3 worldPos)
        {
            Vector3 local = worldPos - transform.position;
            float px = Mathf.Clamp01((local.x + gridWorldSize.x / 2f) / gridWorldSize.x);
            float py = Mathf.Clamp01((local.z + gridWorldSize.y / 2f) / gridWorldSize.y);
            int x = Mathf.Clamp(Mathf.FloorToInt(px * _sizeX), 0, _sizeX - 1);
            int y = Mathf.Clamp(Mathf.FloorToInt(py * _sizeY), 0, _sizeY - 1);
            return _grid[x, y];
        }

        public IEnumerable<GridNode> GetNeighbours(GridNode node)
        {
            for (int dx = -1; dx <= 1; dx++)
            {
                for (int dy = -1; dy <= 1; dy++)
                {
                    if (dx == 0 && dy == 0) continue;
                    bool diagonal = dx != 0 && dy != 0;
                    if (diagonal && !allowDiagonals) continue;

                    int nx = node.x + dx;
                    int ny = node.y + dy;
                    if (nx < 0 || ny < 0 || nx >= _sizeX || ny >= _sizeY) continue;

                    // Evita "cortar esquinas" entre dos paredes en diagonal
                    if (diagonal && (!_grid[node.x + dx, node.y].walkable || !_grid[node.x, node.y + dy].walkable))
                        continue;

                    yield return _grid[nx, ny];
                }
            }
        }

        private void OnDrawGizmos()
        {
            if (!drawGizmos) return;
            Gizmos.color = Color.white;
            Gizmos.DrawWireCube(transform.position, new Vector3(gridWorldSize.x, 0.1f, gridWorldSize.y));
            if (_grid == null) return;

            foreach (GridNode n in _grid)
            {
                if (!n.walkable) Gizmos.color = new Color(1f, 0f, 0f, 0.35f);
                else if (n.terrainCost > 1f) Gizmos.color = new Color(0.2f, 0.6f, 1f, 0.45f);
                else Gizmos.color = new Color(1f, 1f, 1f, 0.08f);

                if (lastPath != null && lastPath.Contains(n)) Gizmos.color = new Color(1f, 0.55f, 0f, 0.9f);
                Gizmos.DrawCube(n.worldPosition, new Vector3(nodeSize * 0.9f, 0.05f, nodeSize * 0.9f));
            }
        }
    }
}
