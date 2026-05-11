namespace EventViewer.Models;

public record EventData(long TimestampUs, float X, float Y, bool Polarity);

public record WarpedEvent(float X, float Y, bool Polarity, long OriginalTimestamp);

public enum WarpTargetMode
{
    Start,
    Middle,
    End,
    Arbitrary
}
