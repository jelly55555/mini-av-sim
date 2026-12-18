using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using UnityEngine;

namespace AwsimChainBridge
{
    [Serializable]
    public class BridgePoint
    {
        public float x;
        public float y;
    }

    [Serializable]
    public class BridgeSignal
    {
        public long id;
        public string state;
        public BridgePoint[] light_positions;
    }

    [Serializable]
    public class BridgeActor
    {
        public string id;
        public string kind;
        public float x;
        public float y;
        public float z;
        public float yaw;
        public float length;
        public float width;
        public float height;
    }

    [Serializable]
    public class BridgeState
    {
        public int version;
        public int sequence;
        public double wall_time;
        public double sim_time;
        public BridgeSignal[] signals;
        public BridgeActor[] actors;
    }

    [Serializable]
    public class BridgeConfig
    {
        public string state_file;
    }

    public static class Bootstrap
    {
        public static void Initialize()
        {
            try
            {
                if (GameObject.Find("AwsimChainBridge") != null)
                {
                    return;
                }
                GameObject root = new GameObject("AwsimChainBridge");
                UnityEngine.Object.DontDestroyOnLoad(root);
                root.AddComponent<BridgeBehaviour>();
                Debug.Log("[AwsimChainBridge] bootstrap loaded");
            }
            catch (Exception exception)
            {
                Debug.LogError("[AwsimChainBridge] bootstrap failed: " + exception);
            }
        }
    }

    public class BridgeBehaviour : MonoBehaviour
    {
        private const string GameObjectName = "AwsimChainBridge";
        private const float PollIntervalSeconds = 0.01f;
        // 自研节点用独立 timer 高频写入 actor 位姿；桥接尽量每帧读取，
        // 避免把 10Hz 规划 tick 的离散跳变直接放大成 3D 抖动。
        // 5s 容忍软件渲染/CPU 争用造成的偶发调度延迟。
        private const float StateStaleSeconds = 5.0f;

        private string statePath;
        private bool? loadedBridgeConfig;
        private bool configured;
        private bool hasReceivedState;
        private bool warnedReadError;
        private bool warnedSignalMapping;
        private bool warnedEnvironment;
        private bool warnedPrefab;
        private bool lastStateStale;
        private int lastSequence = -1;
        private float nextPoll;

        private Type trafficLightType;
        private Type trafficLightLaneletIdType;
        private Type environmentType;
        private Type spawnerType;

        private MethodInfo getBulbDataMethod;
        private MethodInfo setBulbDataMethod;
        private PropertyInfo bulbTypeProperty;
        private PropertyInfo bulbColorProperty;
        private PropertyInfo bulbStatusProperty;
        private ConstructorInfo bulbDataConstructor;
        private Type bulbDataType;

        private readonly Dictionary<long, List<Component>> signalTargets =
            new Dictionary<long, List<Component>>();
        private readonly Dictionary<long, string> lastAppliedSignalState =
            new Dictionary<long, string>();
        private readonly Dictionary<long, float> lastAppliedSignalTime =
            new Dictionary<long, float>();
        private readonly Dictionary<string, GameObject> actors =
            new Dictionary<string, GameObject>();
        private readonly Dictionary<string, float> actorVisualLifts =
            new Dictionary<string, float>();

        private GameObject actorsRoot;
        private GameObject[] carPrefabs;
        private GameObject pedestrianPrefab;
        private Vector3 mgrsOffset;
        private bool environmentOffsetReady;

        private void Awake()
        {
            actorsRoot = new GameObject("AwsimChainBridgeActors");
            actorsRoot.transform.SetParent(transform, false);
        }

        private void Update()
        {
            if (Time.unscaledTime < nextPoll)
            {
                return;
            }
            nextPoll = Time.unscaledTime + PollIntervalSeconds;

            if (!configured)
            {
                Configure();
            }
            if (string.IsNullOrEmpty(statePath))
            {
                return;
            }
            if (!EnsureRuntimeTypes())
            {
                return;
            }
            if (!EnsureSignalMapping())
            {
                return;
            }
            if (!EnsureEnvironment())
            {
                return;
            }

            if (!File.Exists(statePath))
            {
                HandleNoState();
                return;
            }
            string text;
            try
            {
                text = File.ReadAllText(statePath);
            }
            catch (Exception exception)
            {
                if (!warnedReadError)
                {
                    Debug.LogWarning("[AwsimChainBridge] state read failed: " + exception.Message);
                    warnedReadError = true;
                }
                return;
            }
            warnedReadError = false;

            BridgeState state;
            try
            {
                state = JsonUtility.FromJson<BridgeState>(text);
            }
            catch (Exception exception)
            {
                Debug.LogWarning("[AwsimChainBridge] state parse failed: " + exception.Message);
                return;
            }
            if (state == null)
            {
                return;
            }
            double now = (DateTime.UtcNow - new DateTime(1970, 1, 1, 0, 0, 0, DateTimeKind.Utc)).TotalSeconds;
            if (state.wall_time <= 0.0 || now - state.wall_time > StateStaleSeconds)
            {
                HandleNoState();
                return;
            }
            if (!hasReceivedState)
            {
                hasReceivedState = true;
                Debug.Log("[AwsimChainBridge] first state received: seq=" + state.sequence);
            }
            lastStateStale = false;
            if (state.sequence == lastSequence)
            {
                return;
            }
            lastSequence = state.sequence;
            ApplySignals(state.signals);
            ApplyActors(state.actors);
        }

        private void Configure()
        {
            if (loadedBridgeConfig != true)
            {
                loadedBridgeConfig = true;
                statePath = Environment.GetEnvironmentVariable("AWSIM_CHAIN_VISUAL_STATE");
                if (string.IsNullOrEmpty(statePath))
                {
                    string configPath = Path.Combine(Application.dataPath, "AwsimChainBridge.config.json");
                    try
                    {
                        if (File.Exists(configPath))
                        {
                            BridgeConfig config = JsonUtility.FromJson<BridgeConfig>(
                                File.ReadAllText(configPath)
                            );
                            if (config != null)
                            {
                                statePath = config.state_file;
                            }
                        }
                    }
                    catch (Exception exception)
                    {
                        Debug.LogWarning("[AwsimChainBridge] config read failed: " + exception.Message);
                    }
                }
                if (string.IsNullOrEmpty(statePath))
                {
                    Debug.LogWarning(
                        "[AwsimChainBridge] no state path; set AWSIM_CHAIN_VISUAL_STATE or install the bridge config"
                    );
                }
                else
                {
                    Debug.Log("[AwsimChainBridge] state path: " + statePath);
                }
            }
            configured = true;
        }

        private static Type FindType(string fullName)
        {
            Type found = Type.GetType(fullName + ", Assembly-CSharp");
            if (found != null)
            {
                return found;
            }
            Assembly[] assemblies = AppDomain.CurrentDomain.GetAssemblies();
            for (int i = 0; i < assemblies.Length; i++)
            {
                try
                {
                    found = assemblies[i].GetType(fullName, false, false);
                }
                catch (Exception)
                {
                    found = null;
                }
                if (found != null)
                {
                    return found;
                }
            }
            return null;
        }

        private bool EnsureRuntimeTypes()
        {
            if (trafficLightType == null)
            {
                trafficLightType = FindType("AWSIM.TrafficLight");
                trafficLightLaneletIdType = FindType("AWSIM.TrafficLightLaneletID");
                environmentType = FindType("AWSIM.Environment");
                spawnerType = FindType("AWSIM.RVIZNPCSpawner");
                if (trafficLightType == null || trafficLightLaneletIdType == null)
                {
                    return false;
                }
                getBulbDataMethod = trafficLightType.GetMethod(
                    "GetBulbData",
                    BindingFlags.Instance | BindingFlags.Public
                );
                if (getBulbDataMethod == null)
                {
                    Debug.LogError("[AwsimChainBridge] TrafficLight.GetBulbData not found");
                    return false;
                }
                bulbDataType = getBulbDataMethod.ReturnType;
                if (bulbDataType.IsArray)
                {
                    bulbDataType = bulbDataType.GetElementType();
                }
                setBulbDataMethod = trafficLightType.GetMethod(
                    "SetBulbData",
                    BindingFlags.Instance | BindingFlags.Public,
                    null,
                    new[] { bulbDataType.MakeArrayType() },
                    null
                );
                bulbTypeProperty = bulbDataType.GetProperty("Type");
                bulbColorProperty = bulbDataType.GetProperty("Color");
                bulbStatusProperty = bulbDataType.GetProperty("Status");
                if (setBulbDataMethod == null || bulbTypeProperty == null ||
                    bulbColorProperty == null || bulbStatusProperty == null)
                {
                    string names = "";
                    MethodInfo[] methods = trafficLightType.GetMethods(
                        BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic
                    );
                    for (int i = 0; i < methods.Length; i++)
                    {
                        if (methods[i].Name == "GetBulbData" || methods[i].Name == "SetBulbData")
                        {
                            names += methods[i].Name + "(" + methods[i].GetParameters().Length + ");";
                        }
                    }
                    PropertyInfo[] properties = bulbDataType.GetProperties(
                        BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic
                    );
                    string propertyNames = "";
                    for (int i = 0; i < properties.Length; i++)
                    {
                        propertyNames += properties[i].Name + ";";
                    }
                    FieldInfo[] fields = bulbDataType.GetFields(
                        BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic
                    );
                    string fieldNames = "";
                    for (int i = 0; i < fields.Length; i++)
                    {
                        fieldNames += fields[i].Name + ";";
                    }
                    Debug.LogError(
                        "[AwsimChainBridge] TrafficLight bulb API not found; methods="
                        + names + " set=" + (setBulbDataMethod != null)
                        + " bulbDataType=" + bulbDataType.FullName
                        + " props=" + propertyNames + " fields=" + fieldNames
                    );
                    return false;
                }
                bulbDataConstructor = bulbDataType.GetConstructor(
                    new[]
                    {
                        bulbTypeProperty.PropertyType,
                        bulbColorProperty.PropertyType,
                        bulbStatusProperty.PropertyType,
                    }
                );
                if (bulbDataConstructor == null)
                {
                    Debug.LogError("[AwsimChainBridge] BulbData constructor not found");
                    return false;
                }
            }
            return true;
        }

        private bool EnsureSignalMapping()
        {
            if (signalTargets.Count > 0)
            {
                return true;
            }
            UnityEngine.Object[] lights = UnityEngine.Object.FindObjectsOfType(trafficLightType, false);
            if (lights == null || lights.Length == 0)
            {
                return false;
            }
            for (int i = 0; i < lights.Length; i++)
            {
                Component light = lights[i] as Component;
                if (light == null)
                {
                    continue;
                }
                Component laneletId = light.GetComponent(trafficLightLaneletIdType);
                if (laneletId == null)
                {
                    continue;
                }
                List<long> ids = ReadRelationIds(laneletId);
                for (int j = 0; j < ids.Count; j++)
                {
                    List<Component> targets;
                    if (!signalTargets.TryGetValue(ids[j], out targets))
                    {
                        targets = new List<Component>();
                        signalTargets.Add(ids[j], targets);
                    }
                    if (!targets.Contains(light))
                    {
                        targets.Add(light);
                    }
                }
            }
            if (signalTargets.Count == 0)
            {
                if (!warnedSignalMapping)
                {
                    Debug.LogWarning(
                        "[AwsimChainBridge] traffic lights found but no relationID mapping; "
                        + "3D signal colors cannot be synchronized"
                    );
                    warnedSignalMapping = true;
                }
                return false;
            }
            Debug.Log(
                "[AwsimChainBridge] mapped relations=" + signalTargets.Count
                + ", traffic_lights=" + lights.Length
            );
            return true;
        }

        private static List<long> ReadRelationIds(Component laneletId)
        {
            List<long> ids = new List<long>();
            FieldInfo field = laneletId.GetType().GetField(
                "relationID",
                BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic
            );
            if (field == null)
            {
                return ids;
            }
            object value = field.GetValue(laneletId);
            AppendRelationIds(value, ids);
            return ids;
        }

        private static void AppendRelationIds(object value, List<long> ids)
        {
            if (value == null)
            {
                return;
            }
            string text = value as string;
            if (text != null)
            {
                AppendHexOrDecimalRelationIds(text, ids);
                return;
            }
            byte[] bytes = value as byte[];
            if (bytes != null)
            {
                AppendLittleEndianLongs(bytes, ids);
                return;
            }
            IEnumerable sequence = value as IEnumerable;
            if (sequence != null)
            {
                foreach (object item in sequence)
                {
                    if (item == null)
                    {
                        continue;
                    }
                    try
                    {
                        ids.Add(Convert.ToInt64(item));
                    }
                    catch (Exception)
                    {
                        string itemText = item as string;
                        if (itemText != null)
                        {
                            AppendHexOrDecimalRelationIds(itemText, ids);
                        }
                    }
                }
            }
        }

        private static void AppendHexOrDecimalRelationIds(string text, List<long> ids)
        {
            if (string.IsNullOrEmpty(text))
            {
                return;
            }
            if (text.IndexOf(',') >= 0 || text.IndexOf(';') >= 0 || text.IndexOf(' ') >= 0)
            {
                string[] parts = text.Split(new[] { ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries);
                for (int i = 0; i < parts.Length; i++)
                {
                    long parsed;
                    if (long.TryParse(parts[i], out parsed))
                    {
                        ids.Add(parsed);
                    }
                }
                return;
            }
            bool hex = text.Length >= 16 && (text.Length % 16) == 0;
            if (hex)
            {
                for (int i = 0; i < text.Length; i++)
                {
                    char c = text[i];
                    bool allowed = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
                    if (!allowed)
                    {
                        hex = false;
                        break;
                    }
                }
            }
            if (hex)
            {
                for (int i = 0; i < text.Length; i += 16)
                {
                    try
                    {
                        byte[] bytes = new byte[8];
                        for (int j = 0; j < 8; j++)
                        {
                            bytes[j] = Convert.ToByte(text.Substring(i + j * 2, 2), 16);
                        }
                        AppendLittleEndianLongs(bytes, ids);
                    }
                    catch (Exception)
                    {
                        // ignore malformed chunk
                    }
                }
            }
            else
            {
                long parsed;
                if (long.TryParse(text, out parsed))
                {
                    ids.Add(parsed);
                }
            }
        }

        private static void AppendLittleEndianLongs(byte[] bytes, List<long> ids)
        {
            for (int offset = 0; offset + 8 <= bytes.Length; offset += 8)
            {
                long value = 0;
                for (int j = 0; j < 8; j++)
                {
                    value |= ((long)bytes[offset + j]) << (8 * j);
                }
                ids.Add(value);
            }
        }

        private bool EnsureEnvironment()
        {
            if (environmentOffsetReady)
            {
                return true;
            }
            if (environmentType == null)
            {
                return false;
            }
            UnityEngine.Object environment = UnityEngine.Object.FindObjectOfType(environmentType);
            if (environment == null)
            {
                if (!warnedEnvironment)
                {
                    Debug.LogWarning("[AwsimChainBridge] AWSIM.Environment instance not found");
                    warnedEnvironment = true;
                }
                return false;
            }
            try
            {
                PropertyInfo property = environmentType.GetProperty("MgrsOffsetPosition");
                if (property != null)
                {
                    mgrsOffset = (Vector3)property.GetValue(environment, null);
                    environmentOffsetReady = true;
                }
            }
            catch (Exception exception)
            {
                Debug.LogWarning("[AwsimChainBridge] mgrs offset read failed: " + exception.Message);
            }
            return environmentOffsetReady;
        }

        private void HandleNoState()
        {
            bool stale = hasReceivedState;
            if (!stale)
            {
                return;
            }
            if (!lastStateStale)
            {
                Debug.LogWarning("[AwsimChainBridge] visual state stale/missing; clearing actors and route signals");
                lastStateStale = true;
            }
            ClearActors();
            SetStaleSignals();
        }

        private void SetStaleSignals()
        {
            if (signalTargets.Count == 0)
            {
                return;
            }
            foreach (KeyValuePair<long, List<Component>> pair in signalTargets)
            {
                if (!stateSignalsHave(pair.Key))
                {
                    continue;
                }
                ApplySignalState(pair.Key, "red");
            }
        }

        private readonly HashSet<long> observedSignalIds = new HashSet<long>();

        private bool stateSignalsHave(long id)
        {
            return observedSignalIds.Contains(id);
        }

        private void ApplySignals(BridgeSignal[] signals)
        {
            if (signals == null)
            {
                return;
            }
            for (int i = 0; i < signals.Length; i++)
            {
                BridgeSignal signal = signals[i];
                if (signal == null)
                {
                    continue;
                }
                observedSignalIds.Add(signal.id);
                ApplySignalState(signal.id, signal.state);
            }
        }

        private void ApplySignalState(long id, string state)
        {
            List<Component> targets;
            if (!signalTargets.TryGetValue(id, out targets) || targets.Count == 0)
            {
                if (!warnedSignalMapping)
                {
                    Debug.LogWarning("[AwsimChainBridge] no 3D traffic light for signal " + id);
                    warnedSignalMapping = true;
                }
                return;
            }
            string normalized = NormalizeSignalState(state);
            string previous;
            bool changed = !lastAppliedSignalState.TryGetValue(id, out previous) || previous != normalized;
            if (!changed)
            {
                float lastApplied;
                if (
                    lastAppliedSignalTime.TryGetValue(id, out lastApplied)
                    && Time.unscaledTime - lastApplied < 0.5f
                )
                {
                    return;
                }
            }
            for (int i = 0; i < targets.Count; i++)
            {
                SetBulbs(targets[i], normalized);
            }
            lastAppliedSignalTime[id] = Time.unscaledTime;
            if (changed)
            {
                lastAppliedSignalState[id] = normalized;
                Debug.Log(
                    "[AwsimChainBridge] signal " + id + " -> " + normalized
                    + " on " + targets.Count + " 3D heads"
                );
            }
        }

        private static string NormalizeSignalState(string state)
        {
            if (state == null)
            {
                return "off";
            }
            string lower = state.ToLowerInvariant();
            if (lower == "red" || lower == "yellow" || lower == "green")
            {
                return lower;
            }
            return "off";
        }

        private void SetBulbs(Component component, string state)
        {
            try
            {
                Array current = getBulbDataMethod.Invoke(component, null) as Array;
                if (current == null)
                {
                    return;
                }
                Type stateType = bulbTypeProperty.PropertyType;
                Type colorType = bulbColorProperty.PropertyType;
                Type statusType = bulbStatusProperty.PropertyType;
                int desiredColor = state == "yellow" ? 1 : (state == "green" ? 2 : 0);
                object colorValue = Enum.ToObject(colorType, desiredColor);
                Array replacement = Array.CreateInstance(bulbDataType, current.Length);
                for (int i = 0; i < current.Length; i++)
                {
                    object bulb = current.GetValue(i);
                    object typeValue;
                    if (bulbTypeProperty.GetIndexParameters().Length == 0)
                    {
                        typeValue = bulbTypeProperty.GetValue(bulb, null);
                    }
                    else
                    {
                        typeValue = bulbTypeProperty.GetValue(bulb, new object[] { null });
                    }
                    int bulbType = Convert.ToInt32(typeValue);
                    bool on = false;
                    if (state == "red" && bulbType == 1)
                    {
                        on = true;
                    }
                    else if (state == "yellow" && bulbType == 2)
                    {
                        on = true;
                    }
                    else if (state == "green" && bulbType == 3)
                    {
                        on = true;
                    }
                    else if (bulbType == 0 && state != "off")
                    {
                        on = true;
                    }
                    object bulbStatus = Enum.ToObject(statusType, on ? 1 : 0);
                    object newBulb = bulbDataConstructor.Invoke(
                        new[] { typeValue, colorValue, bulbStatus }
                    );
                    replacement.SetValue(newBulb, i);
                }
                setBulbDataMethod.Invoke(component, new object[] { replacement });
            }
            catch (Exception exception)
            {
                Debug.LogWarning(
                    "[AwsimChainBridge] set traffic light failed: " + exception.Message
                );
            }
        }

        private void ApplyActors(BridgeActor[] activeActors)
        {
            Dictionary<string, bool> seen = new Dictionary<string, bool>();
            if (activeActors != null)
            {
                for (int i = 0; i < activeActors.Length; i++)
                {
                    BridgeActor state = activeActors[i];
                    if (state == null || string.IsNullOrEmpty(state.id))
                    {
                        continue;
                    }
                    seen[state.id] = true;
                    UpdateActor(state);
                }
            }
            List<string> toRemove = new List<string>();
            foreach (KeyValuePair<string, GameObject> pair in actors)
            {
                if (!seen.ContainsKey(pair.Key))
                {
                    toRemove.Add(pair.Key);
                }
            }
            for (int i = 0; i < toRemove.Count; i++)
            {
                string id = toRemove[i];
                GameObject existing;
                if (actors.TryGetValue(id, out existing))
                {
                    if (existing != null)
                    {
                        UnityEngine.Object.Destroy(existing);
                    }
                    actors.Remove(id);
                    actorVisualLifts.Remove(id);
                    Debug.Log("[AwsimChainBridge] removed actor " + id);
                }
            }
        }

        private void UpdateActor(BridgeActor actor)
        {
            GameObject existing;
            if (actors.TryGetValue(actor.id, out existing) && existing != null)
            {
                float lift;
                if (!actorVisualLifts.TryGetValue(actor.id, out lift))
                {
                    lift = GetVisualBottomOffset(existing);
                    actorVisualLifts[actor.id] = lift;
                }
                PositionActor(existing, actor, lift);
                return;
            }
            if (existing != null)
            {
                UnityEngine.Object.Destroy(existing);
                actors.Remove(actor.id);
                actorVisualLifts.Remove(actor.id);
            }
            GameObject created = CreateActor(actor);
            if (created == null)
            {
                return;
            }
            actors[actor.id] = created;
            float visualLift;
            actorVisualLifts.TryGetValue(actor.id, out visualLift);
            Debug.Log(
                "[AwsimChainBridge] spawned actor " + actor.id + " (" + actor.kind
                + ", z=" + actor.z.ToString("F3")
                + ", lift=" + visualLift.ToString("F3") + ")"
            );
        }

        private GameObject CreateActor(BridgeActor actor)
        {
            EnsurePrefabs();
            GameObject prefab = null;
            if (actor.kind == "vehicle")
            {
                if (carPrefabs != null && carPrefabs.Length > 0)
                {
                    int index = Math.Abs(actor.id.GetHashCode()) % carPrefabs.Length;
                    prefab = carPrefabs[index];
                }
            }
            else
            {
                prefab = pedestrianPrefab;
            }

            if (prefab != null)
            {
                GameObject instance = UnityEngine.Object.Instantiate(prefab);
                instance.name = "AwsimChainActor_" + actor.id;
                instance.transform.SetParent(actorsRoot.transform, false);
                FreezePrefab(instance);
                float lift = GetVisualBottomOffset(instance);
                actorVisualLifts[actor.id] = lift;
                PositionActor(instance, actor, lift);
                return instance;
            }
            if (!warnedPrefab)
            {
                Debug.LogWarning(
                    "[AwsimChainBridge] AWSIM actor prefabs not found; using primitive fallback"
                );
                warnedPrefab = true;
            }
            return CreatePrimitiveActor(actor);
        }

        private GameObject CreatePrimitiveActor(BridgeActor actor)
        {
            PrimitiveType type = actor.kind == "vehicle" ? PrimitiveType.Cube : PrimitiveType.Capsule;
            GameObject primitive = GameObject.CreatePrimitive(type);
            primitive.name = "AwsimChainActor_" + actor.id;
            primitive.transform.SetParent(actorsRoot.transform, false);
            Collider collider = primitive.GetComponent<Collider>();
            if (collider != null)
            {
                collider.enabled = false;
            }
            if (actor.kind == "vehicle")
            {
                primitive.transform.localScale = new Vector3(
                    Math.Max(actor.width, 0.5f),
                    Math.Max(actor.height, 0.5f),
                    Math.Max(actor.length, 1.0f)
                );
            }
            else
            {
                primitive.transform.localScale = new Vector3(
                    Math.Max(actor.width, 0.4f),
                    Math.Max(actor.height * 0.5f, 0.8f),
                    Math.Max(actor.width, 0.4f)
                );
            }
            Renderer renderer = primitive.GetComponent<Renderer>();
            if (renderer != null)
            {
                Material material = renderer.material;
                material.color = actor.kind == "vehicle"
                    ? new Color(0.22f, 0.55f, 1.0f, 1.0f)
                    : new Color(1.0f, 0.55f, 0.12f, 1.0f);
            }
            float primitiveLift = GetVisualBottomOffset(primitive);
            actorVisualLifts[actor.id] = primitiveLift;
            PositionActor(primitive, actor, primitiveLift);
            return primitive;
        }

        private void FreezePrefab(GameObject instance)
        {
            Behaviour[] behaviours = instance.GetComponentsInChildren<Behaviour>(true);
            for (int i = 0; i < behaviours.Length; i++)
            {
                behaviours[i].enabled = false;
            }
            Rigidbody[] bodies = instance.GetComponentsInChildren<Rigidbody>(true);
            for (int i = 0; i < bodies.Length; i++)
            {
                bodies[i].isKinematic = true;
                bodies[i].useGravity = false;
            }
            Collider[] colliders = instance.GetComponentsInChildren<Collider>(true);
            for (int i = 0; i < colliders.Length; i++)
            {
                colliders[i].enabled = false;
            }
        }

        private float GetVisualBottomOffset(GameObject instance)
        {
            if (instance == null)
            {
                return 0.0f;
            }
            Vector3 previousPosition = instance.transform.position;
            Quaternion previousRotation = instance.transform.rotation;
            instance.transform.position = Vector3.zero;
            instance.transform.rotation = Quaternion.identity;
            Renderer[] renderers = instance.GetComponentsInChildren<Renderer>(true);
            bool hasBounds = false;
            Bounds combined = new Bounds();
            for (int i = 0; i < renderers.Length; i++)
            {
                if (!renderers[i].enabled || !renderers[i].gameObject.activeInHierarchy)
                {
                    continue;
                }
                if (!hasBounds)
                {
                    combined = renderers[i].bounds;
                    hasBounds = true;
                }
                else
                {
                    combined.Encapsulate(renderers[i].bounds);
                }
            }
            instance.transform.position = previousPosition;
            instance.transform.rotation = previousRotation;
            if (!hasBounds)
            {
                return 0.0f;
            }
            // lanelet z 是路面高程；把 prefab 最低的可见点放到该高程。
            return -combined.min.y;
        }

        private void PositionActor(GameObject instance, BridgeActor actor, float visualLift)
        {
            float unityX = -(actor.y - mgrsOffset.y);
            float unityZ = actor.x - mgrsOffset.x;
            instance.transform.position = new Vector3(
                unityX,
                actor.z - mgrsOffset.z + visualLift,
                unityZ
            );
            instance.transform.rotation = Quaternion.Euler(
                0.0f,
                -actor.yaw * 57.29578f,
                0.0f
            );
        }

        private void EnsurePrefabs()
        {
            if (carPrefabs != null || pedestrianPrefab != null || spawnerType == null)
            {
                return;
            }
            UnityEngine.Object spawner = UnityEngine.Object.FindObjectOfType(spawnerType);
            if (spawner == null)
            {
                return;
            }
            BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
            FieldInfo carsField = spawnerType.GetField("npcCarPrefabs", flags);
            FieldInfo pedestrianField = spawnerType.GetField("npcPedestrianPrefab", flags);
            if (carsField != null)
            {
                carPrefabs = carsField.GetValue(spawner) as GameObject[];
            }
            if (pedestrianField != null)
            {
                pedestrianPrefab = pedestrianField.GetValue(spawner) as GameObject;
            }
        }

        private void ClearActors()
        {
            List<string> ids = new List<string>();
            foreach (KeyValuePair<string, GameObject> pair in actors)
            {
                ids.Add(pair.Key);
            }
            for (int i = 0; i < ids.Count; i++)
            {
                GameObject existing;
                if (actors.TryGetValue(ids[i], out existing) && existing != null)
                {
                    UnityEngine.Object.Destroy(existing);
                }
            }
            actors.Clear();
            actorVisualLifts.Clear();
        }
    }
}
