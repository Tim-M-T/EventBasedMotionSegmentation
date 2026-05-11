using System.IO;
using System.Security.AccessControl;


namespace MotionSegmentationLib
{
    public class MotionCompensationSegmentation
    {

        /// <summary>
        /// Function to update the motion parameters (theta) for each cluster (6)
        /// </summary>
        /// <param name="theta"></param>
        /// <param name="gradient"></param>
        /// <param name="learningRate"></param>
        /// <returns></returns>
        private double[] UpdateMotionParameters(double[] theta, double[] gradient)
        {
            for(int i = 0; i < theta.Length; i++)
            {
                theta[i] += gradient[i];
            }
            return theta;
        }


        /// <summary>
        /// Main function to run the motion compensation segmentation algorithm on a batch of events. 
        /// This function iteratively updates the motion parameters (theta) for each cluster and the probability of each event 
        /// belonging to each cluster (P) based on the warped event images and their variance.
        /// </summary>
        /// <param name="step">step size for gradient ascent</param>
        /// <param name="maxIters"></param>
        /// <param name="cameraDimensions"></param>
        /// <param name="nClusters"></param>
        /// <param name="events"></param>
        /// <param name="t_ref"></param>
        /// <param name="P"></param>
        /// <param name="theta"></param>
        public string RunMotionSegmentationOnBatch(double step, int maxIters, int[] cameraDimensions, int nClusters, 
                                                        SegmentationSet batch)
        {
            // Log the progress of the algorithm for debugging and analysis
            StringWriter logWriter = new StringWriter();

            Double initialstep = step;
            List<double[,]> warpedImages = new List<double[,]>();
            int nEvts = batch.events.Count; // Number of events in the current batch

            logWriter.WriteLine($"Processing batch with {nEvts} events... ");

            // Run the algorithm for a set number of iterations
            for(int iter = 0; iter < maxIters; iter++)
            {
                logWriter.WriteLine($"Iteration {iter+1}/{maxIters}");

                // Reduce step size
                step = initialstep * (1.0 - (double)iter / maxIters); // Linear decay of step size

                // Calculate the IWEs
                warpedImages.Clear();
                for(int cluster = 0; cluster < nClusters; cluster++)
                {
                    double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(cameraDimensions, batch.events, batch.Theta[cluster], cluster, batch.reference_time);
                    warpedImages.Add(warpedImage);
                }

                // Update the evnt cluser membership probabilities P for each event and cluster
                logWriter.WriteLine($"Calculating new probabilities for clusters...");
                SegmentationUtilities.UpdateEventProbabilities(batch.events, nClusters, batch.Theta, warpedImages, batch.reference_time, logWriter);


                // Update the motion parameters theta for each cluster based on the current probabilities
                logWriter.WriteLine($"Gradients and motion parameters: ");
                for(int cluster = 0; cluster < nClusters; cluster++)
                {
                    double[] gradient = SegmentationUtilities.CalculateGradient(step, batch.Theta, cluster, cameraDimensions, batch.events, batch.reference_time);
                    batch.Theta[cluster] = UpdateMotionParameters(batch.Theta[cluster], gradient);
                    logWriter.WriteLine($"C{cluster} g: [{gradient[0]:F4}, {gradient[1]:F4}], t: [{batch.Theta[cluster][0]:F4}, {batch.Theta[cluster][1]:F4}]  \t");
                }

            }
            logWriter.WriteLine($"Done");
            return logWriter.ToString();
        }
    }
}