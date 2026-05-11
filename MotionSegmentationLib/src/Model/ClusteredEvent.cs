
namespace MotionSegmentationLib
{   
    public class ClusteredEvent : Event
    {
        public double[] ClusterProbabilities;

        public ClusteredEvent(double timestamp, int x, int y, int polarity, double[] clusterProbabilities)
        {
            this.timestamp = timestamp;
            this.x = x;
            this.y = y;
            this.polarity = polarity;
            this.ClusterProbabilities = clusterProbabilities;
        }
    }
}