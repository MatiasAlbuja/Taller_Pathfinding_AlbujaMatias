using UnityEngine;
using WarehouseBots.Pathfinding;
using WarehouseBots.Robots;
using WarehouseBots.World;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

namespace WarehouseBots.UI
{
    /// <summary>
    /// HUD de depuración para el video: estado de cada robot, pedidos en cola,
    /// charcos activos, puertas y métricas del A* propio.
    /// Teclas: D = abrir/cerrar puertas · S = crear charco · A = pedidos automáticos.
    /// </summary>
    public class WarehouseHUD : MonoBehaviour
    {
        public OrderDispatcher dispatcher;
        public SpillManager spills;
        public AutomaticDoor[] doors;
        public AStarPathfinder aStar;

        private GUIStyle _style;

        private void Update()
        {
#if ENABLE_INPUT_SYSTEM
            var k = Keyboard.current;
            if (k == null) return;
            if (k.dKey.wasPressedThisFrame) ToggleDoors();
            if (k.sKey.wasPressedThisFrame && spills != null) spills.SpawnSpill();
            if (k.aKey.wasPressedThisFrame && dispatcher != null) dispatcher.autoOrders = !dispatcher.autoOrders;
#else
            if (Input.GetKeyDown(KeyCode.D)) ToggleDoors();
            if (Input.GetKeyDown(KeyCode.S) && spills != null) spills.SpawnSpill();
            if (Input.GetKeyDown(KeyCode.A) && dispatcher != null) dispatcher.autoOrders = !dispatcher.autoOrders;
#endif
        }

        private void ToggleDoors()
        {
            if (doors == null) return;
            foreach (AutomaticDoor d in doors) if (d != null) d.Toggle();
        }

        private void OnGUI()
        {
            if (_style == null)
            {
                _style = new GUIStyle(GUI.skin.label) { fontSize = 16 };
                _style.normal.textColor = Color.white;
            }

            GUILayout.BeginArea(new Rect(12, 12, 460, 360), GUI.skin.box);
            GUILayout.Label("ALMACÉN INTELIGENTE · Pathfinding", _style);

            if (dispatcher != null)
            {
                GUILayout.Label($"Pedidos en cola: {dispatcher.PendingCount}   Automáticos: {(dispatcher.autoOrders ? "ON" : "OFF")}", _style);
                foreach (DeliveryRobot r in dispatcher.robots)
                {
                    if (r == null) continue;
                    string fragile = r.CurrentOrder != null && r.CurrentOrder.fragile ? " (frágil)" : "";
                    GUILayout.Label($"  {r.name}: {r.CurrentState}{fragile} · entregas {r.DeliveredCount}", _style);
                }
            }
            if (spills != null) GUILayout.Label($"Charcos activos: {spills.ActiveSpills}", _style);
            if (aStar != null)
                GUILayout.Label($"A* propio: {aStar.LastExpandedNodes} nodos · {aStar.LastSearchMs:F3} ms", _style);

            GUILayout.Label("Clic izq: pedido · Clic der: pedido frágil", _style);
            GUILayout.Label("D: puertas · S: charco · A: pedidos automáticos", _style);
            GUILayout.EndArea();
        }
    }
}
