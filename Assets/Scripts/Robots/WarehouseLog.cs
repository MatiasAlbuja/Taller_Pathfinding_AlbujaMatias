using System.IO;
using UnityEngine;

namespace WarehouseBots.Robots
{
    /// <summary>
    /// Registro de depuración: escribe en la Console y en Logs/AlmacenDebug.log (dentro del proyecto).
    /// Sirve para revisar qué pasó con cada pedido y cada robot.
    /// </summary>
    public static class WarehouseLog
    {
        public static bool enabled = true;
        private static string _path;
        private static bool _started;

        public static void Write(string msg)
        {
            if (!enabled) return;
            string line = $"[{Time.time,7:F2}] {msg}";
            Debug.Log("[Almacén] " + msg);
#if UNITY_EDITOR
            try
            {
                if (!_started)
                {
                    _path = Path.Combine(Application.dataPath, "..", "Logs", "AlmacenDebug.log");
                    Directory.CreateDirectory(Path.GetDirectoryName(_path));
                    File.WriteAllText(_path, "=== Nueva sesión de Play ===\n");
                    _started = true;
                }
                File.AppendAllText(_path, line + "\n");
            }
            catch { /* el registro nunca debe romper el juego */ }
#endif
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        private static void ResetOnPlay() { _started = false; }
    }
}
