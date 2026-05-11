using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Security;
using System.Threading.Tasks;

namespace MotionSegmentationLib
{
    public class MotionSearch
    {
        public double[,] Image { get; private set; }
        public int Width => Image.GetLength(0);
        public int Height => Image.GetLength(1);
        public List<Event> Events { get; private set; }
        public List<Tuple<double[], double>> Variances { get; private set; } // List of tuples containing motion parameters and their corresponding variance

        public MotionSearch(int width, int height, List<Event> events)
        {
            Image = new double[width, height];
            Events = events;
            Variances = new List<Tuple<double[], double>>();
        }

        public void OptimisedGridSearch(double maxVelocity, double velocityStep, int maxIterations, double learningrate)
        {
            // Start all events in the same class
            List<ClusteredEvent> clusteredEvents = Events.Select(e => 
                            new ClusteredEvent(e.timestamp,e.x,e.y,e.polarity,new double[1]{1}))
                            .ToList();
            double reference_time = clusteredEvents[0].timestamp; // Use the timestamp of the first event as reference
            int[] cameraDimensions = new int[] { Events.Max(e=>e.x)+1, Events.Max(e=>e.y)+1 }; // Example dimensions

            // Create Steps
            List<double[]> velocitySteps = new List<double[]>();
            for (double v = -maxVelocity; v <= maxVelocity; v += velocityStep)
            {
                for (double w = -maxVelocity; w <= maxVelocity; w += velocityStep)
                {
                    velocitySteps.Add(new double[] { v, w });
                }
            }

            StringWriter logWriter = new StringWriter();
            // For each velocity step optimise locally
            foreach (var theta in velocitySteps)
            {
                // reset event probabilities for each new initial velocity
                foreach(var evt in clusteredEvents)
                {
                    evt.ClusterProbabilities = new double[1]{1}; // Reset probabilities to initial state
                }
                Console.WriteLine($"Optimizing for initial velocity: v={theta[0]}, w={theta[1]}");
                for(int i = 0; i < maxIterations; i++) // Number of iterations for local optimization
                {
                    // Calculate the gradient of the log-likelihood with respect to the motion parameters (theta)
                    double[] gradient = SegmentationUtilities.CalculateGradient(0.2,
                                                        new List<double[]>{theta},
                                                        0,
                                                        new int[] { Width, Height },
                                                        clusteredEvents,
                                                        reference_time);

                    // Update the motion parameters (theta) using the calculated gradient
                    theta[0] += learningrate * gradient[0]; // Update velocity v
                    theta[1] += learningrate * gradient[1]; // Update velocity w

                    // Calculate warped event images based on the updated motion parameters (theta)
                    // Then update the probability of each event belonging to the cluster based on the warped images and their variance
                    List<double[,]> warpedImages = new List<double[,]>();
                    double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(
                                                cameraDimensions, 
                                                clusteredEvents, 
                                                theta, 
                                                0, 
                                                reference_time);
                    warpedImages.Add(warpedImage);

                    // Update event probabilities based on the warped images and their variance
                    SegmentationUtilities.UpdateEventProbabilities(clusteredEvents, 
                                                                1, 
                                                                new List<double[]>{theta}, 
                                                                warpedImages, 
                                                                reference_time, 
                                                                logWriter);


                    // Compute the variance 
                    warpedImage = SegmentationUtilities.ComputeWarpedEventImage(
                                                cameraDimensions, 
                                                clusteredEvents, 
                                                theta, 
                                                0, 
                                                reference_time);
                    double Variance = SegmentationUtilities.ComputeVariance(warpedImage);
                    Variances.Add(Tuple.Create(theta, Variance));
                }
                Console.WriteLine($"End Velocity: v={theta[0]}, w={theta[1]} with final variance: {Variances.Last().Item2}");
            } 
        }


        public void GridSearch(double maxVelocity, double velocityStep)
        {
            // Start all events in the same class
            List<ClusteredEvent> clusteredEvents = Events.Select(e => 
                            new ClusteredEvent(e.timestamp,e.x,e.y,e.polarity,new double[1]{1}))
                            .ToList();
            double reference_time = clusteredEvents[0].timestamp; // Use the timestamp of the first event as reference
            int[] cameraDimensions = new int[] { Events.Max(e=>e.x)+1, Events.Max(e=>e.y)+1 }; // Example dimensions

                        // Create Steps
            List<double[]> velocitySteps = new List<double[]>();
            for (double v = -maxVelocity; v <= maxVelocity; v += velocityStep)
            {
                for (double w = -maxVelocity; w <= maxVelocity; w += velocityStep)
                {
                    velocitySteps.Add(new double[] { v, w });
                }
            }

            StringWriter logWriter = new StringWriter();
            // For each velocity step optimise locally
            Parallel.ForEach(velocitySteps, theta =>
            {
                // Compute the variance 
                double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(
                                                    cameraDimensions, 
                                                    clusteredEvents, 
                                                    theta, 
                                                    0, 
                                                    reference_time);
                double Variance = SegmentationUtilities.ComputeVariance(warpedImage);
                Variances.Add(Tuple.Create(theta, Variance));
                
            });
        }
    }
}