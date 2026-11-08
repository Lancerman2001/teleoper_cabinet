// Add to the matching XRoboToolkit Unity Client Assets folder and rebuild APK.
// Uses only the existing control-message event and Unity XR impulse API.
using System;
using System.Collections;
using UnityEngine;
using UnityEngine.XR;

public sealed class TeleopHapticsReceiver : MonoBehaviour
{
    [Serializable] private sealed class Pulse
    {
        public int protocol;
        public int hand;
        public float amplitude;
        public int duration_ms;
    }
    private double lastPulse = -100.0;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    private static void Install()
    {
        if (FindObjectOfType<TeleopHapticsReceiver>() != null) return;
        GameObject receiver = new GameObject("TeleopHapticsReceiver");
        DontDestroyOnLoad(receiver);
        receiver.AddComponent<TeleopHapticsReceiver>();
    }
    private void OnEnable() { Robot.TcpHandler.ReceiveFunctionEvent += Receive; }
    private void OnDisable()
    {
        Robot.TcpHandler.ReceiveFunctionEvent -= Receive;
        StopAllCoroutines();
        InputDevices.GetDeviceAtXRNode(XRNode.RightHand).StopHaptics();
    }
    private IEnumerator StopAfter(InputDevice device, float seconds)
    {
        // Some XR runtimes ignore SendHapticImpulse's duration argument.
        yield return new WaitForSecondsRealtime(seconds);
        if (device.isValid) device.StopHaptics();
    }
    private void Receive(string functionName, string value)
    {
        if (functionName != "TeleopHapticV1") return;
        try
        {
            Pulse pulse = JsonUtility.FromJson<Pulse>(value);
            if (pulse == null || pulse.protocol != 1 || pulse.hand != 1
                || float.IsNaN(pulse.amplitude) || float.IsInfinity(pulse.amplitude)
                || pulse.amplitude < 0f || pulse.amplitude > 0.5f
                || pulse.duration_ms < 10 || pulse.duration_ms > 200) return;
            if (Time.realtimeSinceStartupAsDouble - lastPulse < 0.5) return;
            InputDevice device = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
            HapticCapabilities capabilities;
            if (!device.isValid || !device.TryGetHapticCapabilities(out capabilities)
                || !capabilities.supportsImpulse) return;
            bool sent = device.SendHapticImpulse(0u, pulse.amplitude, pulse.duration_ms / 1000f);
            if (sent)
            {
                lastPulse = Time.realtimeSinceStartupAsDouble;
                StartCoroutine(StopAfter(device, pulse.duration_ms / 1000f));
            }
            Debug.Log("Teleop haptic impulse submitted: " + sent);
        }
        catch (Exception error) { Debug.LogWarning("Teleop haptic rejected: " + error.Message); }
    }
}
