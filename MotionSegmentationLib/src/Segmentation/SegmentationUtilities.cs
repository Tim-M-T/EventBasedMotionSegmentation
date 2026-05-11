namespace MotionSegmentationLib
{
    public class SegmentationUtilities
    {
        /// <summary>
        /// Splat an event into the image at the specified coordinates with the given weight.
        /// </summary>
        /// <param name="image"></param>
        /// <param name="x"></param>
        /// <param name="y"></param>
        /// <param name="weight"></param>s
        public static void SplatEvent(double[,] image, Coordinates coords, double weight)
        {
            int x0 = (int)Math.Floor(coords.fX);
            int y0 = (int)Math.Floor(coords.fY);
            int x1 = x0 + 1;
            int y1 = y0 + 1;

            double dx = coords.fX - x0;
            double dy = coords.fY - y0;

            if (x0 >= 0 && x0 < image.GetLength(0) && y0 >= 0 && y0 < image.GetLength(1))
                image[x0, y0] += weight * (1 - dx) * (1 - dy);
            if (x1 >= 0 && x1 < image.GetLength(0) && y0 >= 0 && y0 < image.GetLength(1))
                image[x1, y0] += weight * dx * (1 - dy);
            if (x0 >= 0 && x0 < image.GetLength(0) && y1 >= 0 && y1 < image.GetLength(1))
                image[x0, y1] += weight * (1 - dx) * dy;
            if (x1 >= 0 && x1 < image.GetLength(0) && y1 >= 0 && y1 < image.GetLength(1))
                image[x1, y1] += weight * dx * dy;
        }
        
        /// <summary>
        /// Perform bilinear interpolation to read a value from the image at non-integer coordinates (x, y).
        /// </summary>
        /// <param name="image"></param>
        /// <param name="coords"></param>
        /// <returns></returns>
        public static double BilinearRead(double[,] image, Coordinates coords)
        {
            int x0 = (int)Math.Floor(coords.fX);
            int y0 = (int)Math.Floor(coords.fY);
            int x1 = x0 + 1;
            int y1 = y0 + 1;

            double dx = coords.fX - x0;
            double dy = coords.fY - y0;

            double val = 0;
            if (x0 >= 0 && x0 < image.GetLength(0) && y0 >= 0 && y0 < image.GetLength(1))
                val += image[x0, y0] * (1 - dx) * (1 - dy);
            if (x1 >= 0 && x1 < image.GetLength(0) && y0 >= 0 && y0 < image.GetLength(1))
                val += image[x1, y0] * dx * (1 - dy);
            if (x0 >= 0 && x0 < image.GetLength(0) && y1 >= 0 && y1 < image.GetLength(1))
                val += image[x0, y1] * (1 - dx) * dy;
            if (x1 >= 0 && x1 < image.GetLength(0) && y1 >= 0 && y1 < image.GetLength(1))
                val += image[x1, y1] * dx * dy;

            return val;
        }

        /// <summary>
        /// Calculate the warped coordinates of an event based on the current motion parameters (theta) and the time difference between the event timestamp and a reference time.
        /// </summary>
        /// <param name="evt"></param>
        /// <param name="theta"></param>
        /// <param name="reference_time"></param>
        /// <returns></returns>
        public static Coordinates CalculateWarpedEventCoordinates(Event evt, double[] theta, double reference_time)
        {
            int[] warpedCoords = new int[2]; // Store warped coordinates for each cluster

            double x_shift = theta[0] * (reference_time - evt.timestamp); // Shift in x based on motion parameters and time difference
            double y_shift = theta[1] * (reference_time - evt.timestamp); // Shift in y based on motion parameters and time difference

            double new_X= ((double)evt.x) + x_shift;
            double new_Y= ((double)evt.y) + y_shift;

            return new Coordinates(new_X, new_Y);
        }

        /// <summary>
        /// Compute the warped event image for a given cluster based on the current motion parameters (theta) 
        /// and event probabilities (P).
        /// P should be the probability of each event belonging to the current cluster, which will be used to 
        /// weight the contribution of each event to the warped image.
        /// </summary>
        /// <param name="imageDims">dimensions of the camera sensor [width, height]</param>
        /// <param name="events">the events to produce an image for</param>
        /// <param name="theta">motion parameters for clusters</param>
        /// <param name="clusterIdx">index of which cluster we are using</param>
        /// <param name="reference_time">Reference time the events will be warped to</param>
        /// <returns></returns>
        public static double[,] ComputeWarpedEventImage(int[] imageDims, List<ClusteredEvent> events, double[] theta, int clusterIdx, double reference_time)
        {
            double[,] warpedImage = new double[imageDims[0], imageDims[1]];
            
            for(int k = 0; k < events.Count; k++)
            {
                // Calculate the warped event coordinates based on the current motion parameterss
                Coordinates warpCoords = SegmentationUtilities.CalculateWarpedEventCoordinates(events[k], theta, reference_time);
                if(SegmentationUtilities.InBounds(warpedImage, warpCoords))                
                {
                    // accumulate the warped event into the image using the probability P as a weight
                    //warpedImage[warpCoords.iX, warpCoords.iY] += events[k].ClusterProbabilities[clusterIdx]; 
                    SplatEvent(warpedImage, warpCoords, events[k].ClusterProbabilities[clusterIdx]);
                }
            }
            
            return warpedImage;
        }

               /// <summary>
        /// Convinience funtion to ccalulate IWE and then calculate the variance for use when calculating the 
        /// gradient of the motion parameters
        /// </summary>
        /// <param name="imageDims"></param>
        /// <param name="events"></param>
        /// <param name="theta"></param>
        /// <param name="clusterIdx"></param>
        /// <param name="reference_time"></param>
        /// <returns></returns>
        public static double CalculateDirectVariance(int[] imageDims, List<ClusteredEvent> events, double[] theta, int clusterIdx, double reference_time)
        {
            double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(imageDims, events, theta, clusterIdx, reference_time);
            return SegmentationUtilities.ComputeVariance(warpedImage);
        }

        /// <summary>
        /// Function to update the motion parameters (theta) for each cluster
        /// </summary>
        /// <param name="step"></param>
        /// <param name="theta"></param>
        /// <param name="clusterIdx"></param>
        /// <param name="imageDims"></param>
        /// <param name="events"></param>
        /// <param name="reference_time"></param>
        /// <returns></returns>
        public static double[] CalculateGradient(double step, List<double[]> thetas, int clusterIdx, int[] imageDims, 
                                                        List<ClusteredEvent> events, double reference_time)
        {
            double[] gradient = new double[2];

            // Calculate gradient by finite differences for each motion parameter (vx, vy)
            for(int  i= 0; i < thetas[clusterIdx].Length; i++)
            {
                double[] thetaAsc = new double[2];
                thetaAsc[0] = thetas[clusterIdx][0]; // Gradient for vx
                thetaAsc[1] = thetas[clusterIdx][1]; // Gradient for vy
                thetaAsc[i] += step; 

                double varianceAsc = CalculateDirectVariance(imageDims, events, thetaAsc, clusterIdx, reference_time);

                double[] thetaDesc = new double[2];
                thetaDesc[0] = thetas[clusterIdx][0]; // Gradient for vx
                thetaDesc[1] = thetas[clusterIdx][1]; // Gradient for vy
                thetaDesc[i] -= step; // Gradient for vx
                
                double varianceDesc = CalculateDirectVariance(imageDims, events, thetaDesc, clusterIdx, reference_time);
                gradient[i] = (varianceAsc - varianceDesc) / (2 * step);
            }
            return gradient;
        }

        /// <summary>
        /// Check if the given coordinates are within the bounds of the image dimensions.
        /// </summary>
        /// <param name="image">image to check bounds of</param>
        /// <param name="coords"></param>
        /// <returns></returns>
        public static bool InBounds(double[,] image, Coordinates coords)
        {
            return coords.fX >= 0 && coords.fX < image.GetLength(0)-1 && coords.fY >= 0 && coords.fY < image.GetLength(1)-1;    
        }
    
        /// <summary>
        /// Function to compute the variance of the warped image as a measure of alignment quality (4)
        /// </summary>
        /// <param name="image"></param>
        /// <returns></returns>
        public static double ComputeVariance(double[,] image)
        {
            double mean = 0;
            double variance = 0;
            int count = 0;

            // calculate the mean value of the warped image
            for (int x = 0; x < image.GetLength(0); x++)
            {
                for (int y = 0; y < image.GetLength(1); y++)
                {
                    mean += image[x, y];
                    count++;
                }
            }
            mean /= count;

            // Calculate the variance of the warped image
            for (int x = 0; x < image.GetLength(0); x++)
            {
                for (int y = 0; y < image.GetLength(1); y++)
                {
                    variance += Math.Pow(image[x, y] - mean, 2);
                }
            }
            variance /= count;

            return variance;
        }


        /// <summary>
        /// Function to update the probability of event belonging to each cluster   (7)
        /// </summary>
        /// <param name="evt"></param>
        /// <param name="nCluster"></param>
        /// <param name="theta"></param>
        /// <param name="warpedImages"></param>
        /// <param name="reference_time"></param>
        /// <param name="logWriter"></param>
        /// <returns></returns>
        public static void UpdateEventProbabilities(List<ClusteredEvent> events, int nCluster, List<double[]> theta, List<double[,]> warpedImages, 
                                                                                double reference_time, StringWriter logWriter)
        {

            // If array or image is null, log an error 
            if(warpedImages==null || warpedImages[0] == null)
            {
                throw new ArgumentNullException("Warped images cannot be null");
            }


            // Sum the IWE across all clusters for each pixel to use in the likelihood calculation
            double[,] sumIWE = warpedImages[0].Clone() as double[,];
            for(int x =0; x < warpedImages[0].GetLength(0); x++)
            {
                for(int y = 0; y < warpedImages[0].GetLength(1); y++)
                {
                    // Start from 1 since we already have the first cluster in sumIWE
                    for(int cluster = 1; cluster < nCluster; cluster++)
                    {
                        if(double.IsNaN(warpedImages[cluster][x,y]))
                        {
                            continue;
                        }
                        sumIWE[x,y] += warpedImages[cluster][x, y];
                    }
                }
            }

            // Update the probability of each event belonging to each cluster based on the warped image intensities 
            for(int i = 0; i < events.Count; i++)
            {
                for(int cluster = 0; cluster < nCluster; cluster++)
                {
                    // Calculate the likelihood of the event belonging to the current cluster based on the warped image intensity
                    Coordinates warpCoords = SegmentationUtilities.CalculateWarpedEventCoordinates(events[i], theta[cluster], reference_time);  
                    if(!SegmentationUtilities.InBounds(warpedImages[cluster], warpCoords) 
                        || sumIWE[warpCoords.iX, warpCoords.iY] == 0 
                        || double.IsNaN(warpedImages[cluster][warpCoords.iX, warpCoords.iY]))
                    {
                        events[i].ClusterProbabilities[cluster] = 0;
                        continue;
                    }
                    // double likelihood = warpedImages[cluster][warpCoords.iX, warpCoords.iY] / sumIWE[warpCoords.iX, warpCoords.iY]; 
                    double iweVal = SegmentationUtilities.BilinearRead(warpedImages[cluster], warpCoords);
                    double sumVal = SegmentationUtilities.BilinearRead(sumIWE, warpCoords);
                    double likelihood = (sumVal > 0) ? iweVal / sumVal : 0;


                    if(double.IsNaN(likelihood))
                    {
                        likelihood = 0;
                    }
                    events[i].ClusterProbabilities[cluster] = likelihood;
                }

                // Normalize probabilities across clusters for the current event
                double sumProbs = events[i].ClusterProbabilities.Sum();
                if(sumProbs > 0)
                {
                    for(int cluster = 0; cluster < nCluster; cluster++)
                    {
                        events[i].ClusterProbabilities[cluster] /= sumProbs;
                    }
                }
            }
        }
    }
}