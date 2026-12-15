using System.Collections.Generic;
using System.IO;
using Engam.Prototype;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace Engam.EditorTools
{
    /// <summary>
    /// Builds Assets/Scenes/MotorTest.unity so nobody has to hand-assemble the test scene.
    /// Menu: Engam > Create Motor Test Scene.
    /// Command line: Unity -batchmode -quit -projectPath . -executeMethod Engam.EditorTools.MotorTestSceneBuilder.CreateFromCommandLine
    /// </summary>
    public static class MotorTestSceneBuilder
    {
        public const string ScenePath = "Assets/Scenes/MotorTest.unity";

        [MenuItem("Engam/Create Motor Test Scene")]
        public static void CreateAndOpen()
        {
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            Create();
            EditorSceneManager.OpenScene(ScenePath);
        }

        public static void CreateFromCommandLine()
        {
            Create();
            Debug.Log("Created " + ScenePath);
        }

        static void Create()
        {
            Directory.CreateDirectory(Path.GetDirectoryName(ScenePath));
            var scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);

            var cam = Camera.main;
            if (cam != null)
            {
                cam.transform.position = new Vector3(-0.9f, 1.5f, -2.4f);
                cam.transform.LookAt(new Vector3(0.2f, 0.7f, 0f));
                cam.clearFlags = CameraClearFlags.SolidColor;
                cam.backgroundColor = new Color(0.08f, 0.09f, 0.11f);
            }

            var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
            floor.name = "Floor";
            floor.transform.localScale = new Vector3(6f, 1f, 6f);

            var rig = new GameObject("Motor Test Rig");
            rig.AddComponent<MotorTestRig>();
            rig.AddComponent<ControlRoomHud>();

            EditorSceneManager.SaveScene(scene, ScenePath);

            var scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
            if (!scenes.Exists(s => s.path == ScenePath))
            {
                scenes.Insert(0, new EditorBuildSettingsScene(ScenePath, true));
                EditorBuildSettings.scenes = scenes.ToArray();
            }
            AssetDatabase.SaveAssets();
        }
    }
}
