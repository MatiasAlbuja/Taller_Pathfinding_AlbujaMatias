using System.Collections;
using System.Collections.Generic;
using Unity.AI.Navigation;
using UnityEngine;
using UnityEngine.AI;
using WarehouseBots.Pathfinding;

namespace WarehouseBots.World
{
    /// <summary>
    /// Genera charcos aleatorios en los pasillos y los seca después de un tiempo.
    /// Cada charco es un prefab con:
    ///   - BoxCollider (Is Trigger) en la capa "Spill"  -> lo detecta la grilla del A* propio.
    ///   - NavMeshModifierVolume con área "Wet"          -> cambia el área del NavMesh.
    /// Como cambiar el área de una zona exige regenerar esa parte del NavMesh, después de
    /// cada cambio se llama a NavMeshSurface.UpdateNavMesh() de forma ASÍNCRONA.
    /// </summary>
    public class SpillManager : MonoBehaviour
    {
        public NavMeshSurface surface;
        public PathGrid aStarGrid;
        public GameObject spillPrefab;

        [Header("Zona donde pueden aparecer")]
        public Vector3 areaCenter = Vector3.zero;
        public Vector3 areaSize = new Vector3(24f, 0f, 24f);

        [Header("Ritmo")]
        public float spawnInterval = 8f;
        public float dryTime = 20f;
        public int maxSpills = 4;

        public int ActiveSpills => _spills.Count;

        private readonly List<GameObject> _spills = new List<GameObject>();
        private bool _updating;
        private bool _dirty;

        private void Start()
        {
            StartCoroutine(SpawnLoop());
        }

        private IEnumerator SpawnLoop()
        {
            var wait = new WaitForSeconds(spawnInterval);
            while (true)
            {
                yield return wait;
                if (_spills.Count < maxSpills) SpawnSpill();
            }
        }

        public void SpawnSpill()
        {
            for (int tries = 0; tries < 10; tries++)
            {
                Vector3 p = areaCenter + new Vector3(
                    Random.Range(-areaSize.x / 2f, areaSize.x / 2f), 0f,
                    Random.Range(-areaSize.z / 2f, areaSize.z / 2f));

                // Solo en pasillos caminables
                if (!NavMesh.SamplePosition(p, out NavMeshHit hit, 0.5f, NavMesh.AllAreas)) continue;

                GameObject spill = Instantiate(spillPrefab, hit.position, Quaternion.Euler(0f, Random.Range(0f, 360f), 0f));
                _spills.Add(spill);
                StartCoroutine(DryAfter(spill, dryTime));
                RequestNavUpdate();
                return;
            }
        }

        private IEnumerator DryAfter(GameObject spill, float seconds)
        {
            yield return new WaitForSeconds(seconds);
            _spills.Remove(spill);
            Destroy(spill);
            yield return null; // esperar a que Destroy se aplique antes de regenerar
            RequestNavUpdate();
        }

        /// <summary>Agrupa varias peticiones: nunca hay dos actualizaciones del NavMesh a la vez.</summary>
        private void RequestNavUpdate()
        {
            _dirty = true;
            if (!_updating) StartCoroutine(UpdateNavigation());
        }

        private IEnumerator UpdateNavigation()
        {
            _updating = true;
            while (_dirty)
            {
                _dirty = false;
                yield return new WaitForFixedUpdate(); // colliders en su sitio

                if (surface != null && surface.navMeshData != null)
                {
                    AsyncOperation op = surface.UpdateNavMesh(surface.navMeshData);
                    while (!op.isDone) yield return null;
                }

                if (aStarGrid != null) aStarGrid.BuildGrid();
            }
            _updating = false;
        }

        private void OnDrawGizmosSelected()
        {
            Gizmos.color = new Color(0.2f, 0.6f, 1f, 0.6f);
            Gizmos.DrawWireCube(areaCenter, new Vector3(areaSize.x, 0.1f, areaSize.z));
        }
    }
}
