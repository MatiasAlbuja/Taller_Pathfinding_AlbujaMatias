using System.Collections.Generic;
using UnityEngine;

namespace WarehouseBots.Pathfinding
{
    /// <summary>
    /// Mueve un objeto siguiendo el camino calculado por AStarPathfinder.
    /// Se usa en el robot de comparación "A* propio vs NavMesh".
    /// Recalcula el camino cada 'repathInterval' segundos o si el objetivo se movió.
    /// </summary>
    public class AStarFollower : MonoBehaviour
    {
        public AStarPathfinder pathfinder;
        public Transform target;
        public float speed = 3.5f;
        public float turnSpeed = 720f;
        public float repathInterval = 0.4f;
        public float waypointTolerance = 0.15f;
        [Tooltip("Suaviza el camino quitando nodos intermedios con línea de visión directa.")]
        public bool smoothPath = true;
        public LayerMask obstacleMask;

        private List<Vector3> _path;
        private int _index;
        private float _timer;
        private Vector3 _lastTargetPos;

        private void Update()
        {
            if (target == null || pathfinder == null) return;

            _timer -= Time.deltaTime;
            bool targetMoved = (target.position - _lastTargetPos).sqrMagnitude > 0.25f;
            if (_timer <= 0f || (targetMoved && _timer <= repathInterval * 0.5f))
            {
                Repath();
            }

            FollowPath();
        }

        private void Repath()
        {
            _timer = repathInterval;
            _lastTargetPos = target.position;
            _path = pathfinder.FindPath(transform.position, target.position);
            if (_path != null && smoothPath) _path = Smooth(_path);
            _index = 0;
        }

        private void FollowPath()
        {
            if (_path == null || _index >= _path.Count) return;

            Vector3 wp = _path[_index];
            wp.y = transform.position.y;
            Vector3 dir = wp - transform.position;

            if (dir.magnitude <= waypointTolerance)
            {
                _index++;
                return;
            }

            transform.position = Vector3.MoveTowards(transform.position, wp, speed * Time.deltaTime);
            Quaternion look = Quaternion.LookRotation(dir.normalized, Vector3.up);
            transform.rotation = Quaternion.RotateTowards(transform.rotation, look, turnSpeed * Time.deltaTime);
        }

        /// <summary>
        /// "String pulling" simple: desde cada punto salta al punto más lejano visible.
        /// Elimina el zig-zag típico de las grillas.
        /// </summary>
        private List<Vector3> Smooth(List<Vector3> raw)
        {
            if (raw.Count <= 2) return raw;
            var result = new List<Vector3> { raw[0] };
            int anchor = 0;
            for (int i = 2; i < raw.Count; i++)
            {
                if (!HasLineOfSight(raw[anchor], raw[i]))
                {
                    result.Add(raw[i - 1]);
                    anchor = i - 1;
                }
            }
            result.Add(raw[raw.Count - 1]);
            return result;
        }

        private bool HasLineOfSight(Vector3 a, Vector3 b)
        {
            Vector3 up = Vector3.up * 0.5f;
            Vector3 dir = b - a;
            // SphereCast con el radio aproximado del agente para no rozar paredes
            return !Physics.SphereCast(a + up, 0.3f, dir.normalized, out _, dir.magnitude, obstacleMask, QueryTriggerInteraction.Ignore);
        }

        private void OnDrawGizmos()
        {
            if (_path == null) return;
            Gizmos.color = Color.cyan;
            for (int i = _index; i < _path.Count - 1; i++)
                Gizmos.DrawLine(_path[i] + Vector3.up * 0.2f, _path[i + 1] + Vector3.up * 0.2f);
        }
    }
}
