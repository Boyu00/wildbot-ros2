using System;
using System.Threading;
using WebSocketSharp;

/// <summary>
/// Runs WebSocket.Connect() on a worker thread instead of inside Update().
/// On Windows a refused localhost connection blocks for about 2 seconds, so
/// retrying every 3 seconds from Update() kept Play mode almost frozen while
/// no Python script was listening.
/// </summary>
public static class BackgroundSocketConnect
{
    /// <param name="onOpen">Called on the worker thread once the socket is open.</param>
    /// <param name="onFinished">Always called on the worker thread when the attempt ends.</param>
    public static void Start(WebSocket socket, Action onOpen, Action onFinished)
    {
        ThreadPool.QueueUserWorkItem(_ =>
        {
            try
            {
                socket.Connect();
                if (socket.ReadyState == WebSocketState.Open && onOpen != null)
                    onOpen();
            }
            catch (Exception) { }
            finally
            {
                if (onFinished != null)
                    onFinished();
            }
        });
    }
}
