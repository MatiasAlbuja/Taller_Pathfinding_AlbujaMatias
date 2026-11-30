using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;

namespace WarehouseBots.Pathfinding
{
    /// <summary>
    /// Implementación propia de A* sobre PathGrid.
    ///   f(n) = g(n) + h(n)
    ///   g(n): costo real acumulado desde el inicio (incluye costo de terreno).
    ///   h(n): heurística "octile" (admisible con 8 vecinos) o Manhattan (4 vecinos).
    /// La lista abierta usa un min-heap binario => O(log n) por inserción/extracción.
    /// </summary>
    [RequireComponent(typeof(PathGrid))]
    public class AStarPathfinder : MonoBehaviour
    {
        private const float StraightCost = 1f;
        private const float DiagonalCost = 1.41421356f;

        [Tooltip("Multiplica la heurística. 1 = A* óptimo; >1 = más rápido pero no garantiza el camino óptimo (Weighted A*).")]
        [Min(1f)] public float heuristicWeight = 1f;

        public PathGrid Grid { get; private set; }

        /// <summary>Estadísticas de la última búsqueda (se muestran en el HUD/documento).</summary>
        public int LastExpandedNodes { get; private set; }
        public double LastSearchMs { get; private set; }

        private int _searchId;

        private void Awake()
        {
            Grid = GetComponent<PathGrid>();
        }

        public List<Vector3> FindPath(Vector3 startPos, Vector3 targetPos)
        {
            var sw = Stopwatch.StartNew();
            _searchId++;
            LastExpandedNodes = 0;

            GridNode start = Grid.WorldToNode(startPos);
            GridNode target = Grid.WorldToNode(targetPos);
            if (!start.walkable || !target.walkable)
            {
                LastSearchMs = sw.Elapsed.TotalMilliseconds;
                return null;
            }

            var open = new NodeHeap(Grid.MaxSize);
            var closed = new HashSet<GridNode>();

            Reset(start);
            start.gCost = 0f;
            start.hCost = Heuristic(start, target);
            open.Add(start);

            while (open.Count > 0)
            {
                GridNode current = open.RemoveFirst();
                closed.Add(current);
                LastExpandedNodes++;

                if (current == target)
                {
                    LastSearchMs = sw.Elapsed.TotalMilliseconds;
                    return Retrace(start, target);
                }

                foreach (GridNode neighbour in Grid.GetNeighbours(current))
                {
                    if (!neighbour.walkable || closed.Contains(neighbour)) continue;
                    if (neighbour.searchId != _searchId) Reset(neighbour);

                    bool diagonal = neighbour.x != current.x && neighbour.y != current.y;
                    float step = (diagonal ? DiagonalCost : StraightCost) * neighbour.terrainCost;
                    float newG = current.gCost + step;

                    bool inOpen = open.Contains(neighbour);
                    if (newG < neighbour.gCost || !inOpen)
                    {
                        neighbour.gCost = newG;
                        neighbour.hCost = Heuristic(neighbour, target) * heuristicWeight;
                        neighbour.parent = current;

                        if (!inOpen) open.Add(neighbour);
                        else open.UpdateItem(neighbour);
                    }
                }
            }

            LastSearchMs = sw.Elapsed.TotalMilliseconds;
            return null; // No existe camino
        }

        private void Reset(GridNode n)
        {
            n.searchId = _searchId;
            n.gCost = float.MaxValue;
            n.hCost = 0f;
            n.parent = null;
            n.heapIndex = -1;
        }

        private float Heuristic(GridNode a, GridNode b)
        {
            int dx = Mathf.Abs(a.x - b.x);
            int dy = Mathf.Abs(a.y - b.y);
            if (!Grid.allowDiagonals) return (dx + dy) * StraightCost;                     // Manhattan
            return StraightCost * (dx + dy) + (DiagonalCost - 2f * StraightCost) * Mathf.Min(dx, dy); // Octile
        }

        private List<Vector3> Retrace(GridNode start, GridNode end)
        {
            var nodes = new List<GridNode>();
            GridNode current = end;
            while (current != start)
            {
                nodes.Add(current);
                current = current.parent;
            }
            nodes.Add(start);
            nodes.Reverse();
            Grid.lastPath = nodes;

            var points = new List<Vector3>(nodes.Count);
            foreach (GridNode n in nodes) points.Add(n.worldPosition);
            return points;
        }

        // ------------------------------------------------------------------
        // Min-heap binario ordenado por F (desempate por H).
        // ------------------------------------------------------------------
        private class NodeHeap
        {
            private readonly GridNode[] _items;
            public int Count { get; private set; }

            public NodeHeap(int capacity) { _items = new GridNode[capacity]; }

            public void Add(GridNode n)
            {
                n.heapIndex = Count;
                _items[Count] = n;
                SortUp(n);
                Count++;
            }

            public GridNode RemoveFirst()
            {
                GridNode first = _items[0];
                Count--;
                _items[0] = _items[Count];
                _items[0].heapIndex = 0;
                SortDown(_items[0]);
                first.heapIndex = -1;
                return first;
            }

            public bool Contains(GridNode n)
            {
                return n.heapIndex >= 0 && n.heapIndex < Count && _items[n.heapIndex] == n;
            }

            public void UpdateItem(GridNode n) { SortUp(n); }

            private static int Compare(GridNode a, GridNode b)
            {
                int c = a.FCost.CompareTo(b.FCost);
                if (c == 0) c = a.hCost.CompareTo(b.hCost);
                return c; // negativo => a tiene mayor prioridad
            }

            private void SortUp(GridNode n)
            {
                while (n.heapIndex > 0)
                {
                    int parentIndex = (n.heapIndex - 1) / 2;
                    GridNode parent = _items[parentIndex];
                    if (Compare(n, parent) < 0) Swap(n, parent);
                    else break;
                }
            }

            private void SortDown(GridNode n)
            {
                while (true)
                {
                    int left = n.heapIndex * 2 + 1;
                    int right = left + 1;
                    if (left >= Count) return;

                    int swapIndex = left;
                    if (right < Count && Compare(_items[right], _items[left]) < 0) swapIndex = right;

                    if (Compare(_items[swapIndex], n) < 0) Swap(n, _items[swapIndex]);
                    else return;
                }
            }

            private void Swap(GridNode a, GridNode b)
            {
                _items[a.heapIndex] = b;
                _items[b.heapIndex] = a;
                int tmp = a.heapIndex;
                a.heapIndex = b.heapIndex;
                b.heapIndex = tmp;
            }
        }
    }
}
