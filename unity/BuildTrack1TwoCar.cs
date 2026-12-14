using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using System.Collections.Generic;
using System.IO;

// Editor build script: adds a second F1TENTH vehicle (F1TENTH_2) to the Track 1 scene
// so that ONE AutoDRIVE simulator instance hosts both cars (V1 and V2 in the Socket API).
public class BuildTrack1TwoCar
{
    static T FindChild<T>(GameObject root, string name) where T : Component
    {
        foreach (T c in root.GetComponentsInChildren<T>(true))
            if (c.gameObject.name == name) return c;
        return null;
    }

    public static void Build()
    {
        string srcScene = "Assets/Scenes/F1TENTH_Track1.unity";
        string dstScene = "Assets/Scenes/F1TENTH_Track1_TwoCar.unity";
        Scene scene = EditorSceneManager.OpenScene(srcScene, OpenSceneMode.Single);

        GameObject car1 = null; Socket sock = null;
        foreach (GameObject go in scene.GetRootGameObjects())
        {
            if (go.name == "F1TENTH") car1 = go;
            if (go.name == "Socket") sock = go.GetComponent<Socket>();
        }
        if (car1 == null || sock == null) { Debug.LogError("[TwoCar] missing car1/socket"); EditorApplication.Exit(1); return; }

        // Clone vehicle -> Car 2, parked 8 m above the start line (held later by CoSim)
        GameObject car2 = (GameObject)Object.Instantiate(car1);
        car2.name = "F1TENTH_2";
        car2.transform.position = car1.transform.position + new Vector3(0f, 8f, 0f);
        car2.transform.rotation = car1.transform.rotation;
        car2.GetComponent<Rigidbody>().useGravity = false;

        // Disable duplicate cameras / audio listener on car 2
        string[] camNames = { "Driver's Eye", "Dashcam", "Rearcam", "Preview" };
        foreach (string n in camNames)
        {
            foreach (Transform t in car2.GetComponentsInChildren<Transform>(true))
                if (t.gameObject.name == n) t.gameObject.SetActive(false);
        }

        // Tint car 2 body (blue) to distinguish it from car 1
        Directory.CreateDirectory("Assets/Materials");
        int tinted = 0;
        foreach (Renderer r in car2.GetComponentsInChildren<Renderer>(true))
        {
            Material[] mats = r.sharedMaterials;
            bool changed = false;
            for (int i = 0; i < mats.Length; i++)
            {
                if (mats[i] == null) continue;
                Debug.Log("[TwoCar] material " + mats[i].name + " on " + r.gameObject.name);
                string ln = mats[i].name.ToLower();
                if (ln.Contains("body") || ln.Contains("paint") || ln.Contains("chassis") || ln.Contains("shell") || ln.Contains("car"))
                {
                    Material m = new Material(mats[i]);
                    m.name = "Car2_" + mats[i].name;
                    Color blue = new Color(0.05f, 0.35f, 1.0f, 1f);
                    if (m.HasProperty("_BaseColor")) m.SetColor("_BaseColor", blue);
                    if (m.HasProperty("_Color")) m.SetColor("_Color", blue);
                    string path = "Assets/Materials/" + m.name + "_" + tinted + ".mat";
                    AssetDatabase.CreateAsset(m, path);
                    mats[i] = m; changed = true; tinted++;
                }
            }
            if (changed) r.sharedMaterials = mats;
        }
        Debug.Log("[TwoCar] tinted materials: " + tinted);

        // CoSimManagers (disabled by default) for both vehicles
        CoSimManager[] cs = new CoSimManager[2];
        GameObject[] cars = { car1, car2 };
        for (int i = 0; i < 2; i++)
        {
            CoSimManager cm = cars[i].GetComponent<CoSimManager>();
            if (cm == null) cm = cars[i].AddComponent<CoSimManager>();
            cm.VehicleRigidBody = cars[i].GetComponent<Rigidbody>();
            cm.Teleport = true;
            cm.CoSimPosition = cars[i].transform.position;
            cm.CoSimRotation = cars[i].transform.rotation;
            cm.enabled = false;
            cs[i] = cm;
        }

        // Socket arrays for 2 vehicles (index 0 -> V1, index 1 -> V2)
        sock.CoSimManagers = cs;
        sock.VehicleControllers = new VehicleController[] { car1.GetComponent<VehicleController>(), car2.GetComponent<VehicleController>() };
        sock.LeftWheelEncoders = new WheelEncoder[] { FindChild<WheelEncoder>(car1, "Left Wheel Encoder"), FindChild<WheelEncoder>(car2, "Left Wheel Encoder") };
        sock.RightWheelEncoders = new WheelEncoder[] { FindChild<WheelEncoder>(car1, "Right Wheel Encoder"), FindChild<WheelEncoder>(car2, "Right Wheel Encoder") };
        sock.PositioningSystems = new GPS[] { FindChild<GPS>(car1, "IPS"), FindChild<GPS>(car2, "IPS") };
        sock.InertialMeasurementUnits = new IMU[] { FindChild<IMU>(car1, "IMU"), FindChild<IMU>(car2, "IMU") };
        sock.LIDARUnits = new LIDAR[] { FindChild<LIDAR>(car1, "LIDAR"), FindChild<LIDAR>(car2, "LIDAR") };
        sock.FrontCameras = new Camera[0]; // camera images not needed (keeps telemetry light)
        EditorUtility.SetDirty(sock);

        EditorSceneManager.MarkSceneDirty(scene);
        EditorSceneManager.SaveScene(scene, dstScene);
        Debug.Log("[TwoCar] Scene saved with 2 vehicles");

        Directory.CreateDirectory("/home/rahman/Build/Track1_TwoCar_Sim");
        BuildPlayerOptions opts = new BuildPlayerOptions();
        opts.scenes = new[] { dstScene };
        opts.locationPathName = "/home/rahman/Build/Track1_TwoCar_Sim/Track1_TwoCar_Sim.x86_64";
        opts.target = BuildTarget.StandaloneLinux64;
        opts.options = BuildOptions.None;
        var report = BuildPipeline.BuildPlayer(opts);
        Debug.Log("[TwoCar] Build result: " + report.summary.result + " errors=" + report.summary.totalErrors);
        if (report.summary.result != UnityEditor.Build.Reporting.BuildResult.Succeeded) EditorApplication.Exit(1);
    }
}
