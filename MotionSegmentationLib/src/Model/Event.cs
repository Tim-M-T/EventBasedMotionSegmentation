
namespace MotionSegmentationLib
{
    public class Event
    {
        public double timestamp;
        public int x;
        public int y;
        public int polarity;
        public bool IsPositive => polarity == 1;
    }
}