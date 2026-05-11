namespace MotionSegmentationLib
{
    public class Coordinates
    {
        public double fX { get; set; }
        public double fY { get; set; }
        public int iX { get{ return (int)Math.Round(fX);}  }
        public int iY { get{ return (int)Math.Round(fY);} }

        public Coordinates(double x, double y)
        {
            this.fX = x;
            this.fY = y;
        }
    }
}