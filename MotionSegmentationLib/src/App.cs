using System.Data;
using System.IO;

namespace MotionSegmentationLib
{
    class App
    {
        static void Main(string[] args)
        {
            // Load events from a file
            string filePath = "/mnt/data/Data/Documents/University/Project/Code/EventBasedMotionSegmentation/data/events.txt";
            //string filePath = "/mnt/data/Data/Documents/University/Project/Code/EventBasedMotionSegmentation/data/IROS_Dataset/fast_drone/events.txt"; 
            List<Event> events = DataLoading.LoadEventsFromFile(filePath, timeScale: 1e3, zeroTimestamp: true); // Load events with timestamps in milliseconds and zeroed to the first event

            // Define camera dimensions and number of clusters from args
            int[] cameraDimensions = new int[] { events.Max(e=>e.x)+1, events.Max(e=>e.y)+1 }; // Example dimensions
            int nClusters = 3;
            double step = 0.05;
            double learningRate = 0.5;
            int maxIterations = 100;
            bool filterData = true; // Set to true to apply Short-Term Plasticity filtering
            List<double[]> Theta = new List<double[]>(); // Initialize motion parameters theta for each cluster

            // Handle batches
            int BatchSize = 250000; // Define the batch size for processing events
            

            // Optionally apply Short-Term Plasticity filtering to the events before segmentation
            List<Event> filteredEvents = events; // Initialize filteredEvents with original events
            if(filterData)
            {
                Console.WriteLine("Applying Short-Term Plasticity filter to the events...");
            
                // Create a Short-Term Plasticity filter
                var filter = new ShortTermPlasticityFilter(
                    tauDepression:   10.000,   // 10 ms
                    tauFacilitation:  5.000,   //  5 ms
                    baseUse:          0.3,
                    useIncrement:     0.1,
                    threshold:        0.2
                );

                filteredEvents = filter.Filter(events).Select(e=> e.ScaledEvent).ToList(); // Apply the filter to the first batch of events and extract the scaled events
                Console.WriteLine($"Filtered Events Count:{filteredEvents.Count}, Total Events {events.Count}");
            }

            int currentBatchStartIndex = 0;
            int currentBatchEndIndex = Math.Min(BatchSize, filteredEvents.Count);
            int batchShift = BatchSize/2;
            bool firstBatch = true;
            int batchNumber = 0;
            while(currentBatchStartIndex < filteredEvents.Count){
                Console.WriteLine($"Processing batch of events from index {currentBatchStartIndex} to {currentBatchEndIndex}...");
                
                SegmentationSet segmentationSet;
                if(firstBatch)
                {
                    Theta = new List<double[]>(){ new double[] {0.0, 0.0},
                                                    new double[] {0.1,	0.0},
                                                    new double[] {0, 0.1},
                                }; // Initialize Theta for the first batch with zero motion parameters for the single cluster

                    // Create a SegmentationSet with the loaded events and parameters
                    segmentationSet = new SegmentationSet(cameraDimensions, 
                                                                        filteredEvents.GetRange(currentBatchStartIndex, int.Min(BatchSize, filteredEvents.Count - currentBatchStartIndex)), // Use the first batch of events for the first iteration
                                                                        nClusters, 
                                                                        maxIterations, 
                                                                        step, 
                                                                        learningRate, 
                                                                        Theta,
                                                                        EReferenceTime.FirstEvent,
                                                                        probInitByLocation: true); // Initialize event probabilities based on their spatial location for the first batch
                    firstBatch = false;
                }
                else
                {
                    // Create a SegmentationSet with theta from the previous batch and the new batch of events
                    segmentationSet = new SegmentationSet(cameraDimensions, 
                                                                        filteredEvents.GetRange(currentBatchStartIndex, int.Min(batchShift, filteredEvents.Count - currentBatchStartIndex)), // Use the next batch of events for subsequent iterations
                                                                        nClusters, 
                                                                        maxIterations, 
                                                                        step, 
                                                                        learningRate, 
                                                                        Theta,
                                                                        EReferenceTime.FirstEvent);
                }
                // Run motion compensation segmentation on the batch of events
                MotionCompensationSegmentation motionSegmentation = new MotionCompensationSegmentation();
                string log = motionSegmentation.RunMotionSegmentationOnBatch(step, maxIterations, 
                                                                                            cameraDimensions.Select(d => (int)d).ToArray(), 
                                                                                            nClusters, 
                                                                                            segmentationSet);
                Theta = segmentationSet.Theta; // Update Theta for the next batch based on the results from the current batch

                // outut the final segmentation results (e.g., event probabilities and motion parameters) to a file or console for analysis
                if(!Directory.Exists("results"))
                    Directory.CreateDirectory("results");

                StreamWriter logWriter = new StreamWriter($"results/segmentation_log_batch_{batchNumber}.txt");
                logWriter.Write(log);
                logWriter.Close();

                StreamWriter resultWriter = new StreamWriter($"results/segmentation_results_batch_{batchNumber}.txt");
                // write header line
                resultWriter.WriteLine("EventID\tX\tY\tTimestamp\tClusterID\tProbability");
                // write event data with cluster assignments and probabilities
                for(int i = 0; i < segmentationSet.events.Count; i++)
                {
                    ClusteredEvent evt = segmentationSet.events[i];
                    int assignedCluster = Array.IndexOf(evt.ClusterProbabilities, evt.ClusterProbabilities.Max());
                    resultWriter.WriteLine($"{i}\t{evt.x}\t{evt.y}\t{evt.timestamp}\t{assignedCluster}\t{evt.ClusterProbabilities[assignedCluster]:F4}");
                }
                resultWriter.Close();

                StreamWriter thetaWriter =new StreamWriter($"results/motion_parameters_batch_{batchNumber}.txt");
                thetaWriter.WriteLine("ClusterID\tThetaX\tThetaY");
                for(int cluster = 0; cluster < nClusters; cluster++)
                {
                    thetaWriter.WriteLine($"{cluster}\t{segmentationSet.Theta[cluster][0]:F6}\t{segmentationSet.Theta[cluster][1]:F6}");
                }
                thetaWriter.Close();

                // write the warped images for each cluster to files for visualization
                for(int cluster = 0; cluster < nClusters; cluster++)
                {
                    double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(cameraDimensions, segmentationSet.events, segmentationSet.Theta[cluster], cluster, segmentationSet.reference_time);
                    ImageUtils.SaveClusterImage(warpedImage, cluster, batchNumber,$"results/warped_images_{batchNumber}");
                }

                // Update batch indices for the next iteration
                currentBatchStartIndex += batchShift;
                currentBatchEndIndex = currentBatchStartIndex + BatchSize;
                batchNumber++;
            }
        }

        // static void Main(string[] args)
        // {
        //     // Load events from a file
        //     string filePath = "/mnt/data/Data/Documents/University/Project/Code/EventBasedMotionSegmentation/data/events.txt";
        //     List<Event> allEvents = DataLoading.LoadEventsFromFile(filePath, timeScale: 1e3, zeroTimestamp: true); // Load events with timestamps in milliseconds and zeroed to the first event
        //     List<Event> events = allEvents.Take(250000).ToList(); // Take a subset of events for testing

        //     // Define camera dimensions and number of clusters from args
        //     int[] cameraDimensions = new int[] { events.Max(e=>e.x)+1, events.Max(e=>e.y)+1 }; // Example dimensions
        //     double step = 0.001;
        //     double learningRate = 1.0;
        //     int maxIterations = 1;
        //     List<double[]> Theta = new List<double[]>(); // Initialize motion parameters theta for each cluster

        //     Console.WriteLine($"Loaded {events.Count} events. Starting motion search...");
        //     MotionSearch motionSearch = new MotionSearch(cameraDimensions[0], cameraDimensions[1], events);
        //     //motionSearch.OptimisedGridSearch(maxVelocity: 2.0, velocityStep: step, maxIterations: maxIterations, learningrate:learningRate);
        //     motionSearch.GridSearch(maxVelocity: 2, velocityStep: step);

        //     // foreach(var var in motionSearch.Variances)
        //     // {
        //     //     Console.WriteLine($"Motion Parameters: [{var.Item1[0]:F4}, {var.Item1[1]:F4}], Variance: {var.Item2:F4}");
        //     // }
        //     File.Create("results/motion_search_3.csv").Close(); // Create or clear the output file for variances
        //     StreamWriter varianceWriter = new StreamWriter($"results/motion_search_3.csv");
        //     varianceWriter.WriteLine("VelocityV,VelocityW,Variance");
        //     foreach(var var in motionSearch.Variances)
        //     {
        //         varianceWriter.WriteLine($"{var.Item1[0]:F4},{var.Item1[1]:F4},{var.Item2:F4}");
        //     }
        //     varianceWriter.Close();

        //     // Output images for top 5 motion parameters for visualisation
        //     var top5MotionParameters = motionSearch.Variances.OrderByDescending(v => v.Item2).Take(5);
        //     int clusterID = 0;
        //     int batchId = 0;
        //     List<ClusteredEvent> clusteredEvents = events.Select(e => 
        //                     new ClusteredEvent(e.timestamp,e.x,e.y,e.polarity,new double[1]))
        //                     .ToList();

        //     foreach(var var in top5MotionParameters)
        //     {
        //         double[,] warpedImage = SegmentationUtilities.ComputeWarpedEventImage(cameraDimensions, clusteredEvents, var.Item1, 0, events[0].timestamp);
        //         ImageUtils.SaveClusterImage(warpedImage, clusterID++, batchId++, $"results/motion_search");
        //     }
        // }
    }
}