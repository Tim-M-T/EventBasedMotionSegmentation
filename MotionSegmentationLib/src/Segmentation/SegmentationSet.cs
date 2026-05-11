namespace MotionSegmentationLib
{
    public class SegmentationSet
    {   
        public int[] cameraDimensions = new int[2]; // [width, height] of the camera sensor
        public List<ClusteredEvent> events = new List<ClusteredEvent>();     // List of events in the current batch
        public int nClusters = 4;     // Number of clusters
        public int maxIterations = 50; // Maximum number of iterations for clustering algorithm    
        public double step = 60;       // Step size for motion parameter updates
        public double lr = 0.1;       // Learning rate for motion parameter updates

        public double reference_time; // Reference time for warping events (e.g., timestamp of the first event in the batch)

        // Initialize motion parameters theta for each cluster (vx, vy)
        public List<double[]> Theta = new List<double[]>();

        public SegmentationSet(int[] cameraDimensions, List<Event> events, int nClusters, int maxIterations, double step, double lr, 
                                    EInitialisationType initialisationType, EReferenceTime referenceTimeType = EReferenceTime.Midpoint)
        {
            double[] initP = new double[nClusters];
            for(int i = 0; i < nClusters; i++) { initP[i] = 1.0 / nClusters; } // Initialize probabilities to be uniform across clusters
            this.cameraDimensions = cameraDimensions;
            this.events = events.Select(e => new ClusteredEvent(e.timestamp, e.x, e.y, e.polarity, (double[])initP.Clone())).ToList();
            this.nClusters = nClusters;
            this.maxIterations = maxIterations;
            this.step = step;
            this.lr = lr;

            // Initialize motion parameters theta for each cluster
            switch (initialisationType)
            {
                case EInitialisationType.Random:
                    RandomInitialiation();
                    break;
                case EInitialisationType.Optimised:
                    OptimisedInitialiation();
                    break;
                case EInitialisationType.Zero:
                    ZeroInitialiation();
                    break;
                case EInitialisationType.Grid:
                    // Estimate plausible velocity range from the data itself
                    // For timestamps in ms and pixel coords, this gives px/ms
                    double tSpan = events.Max(e => e.timestamp) - events.Min(e => e.timestamp);
                    double maxDisplacement = Math.Max(cameraDimensions[0], cameraDimensions[1]) * 0.5;
                    double vMax = maxDisplacement / tSpan; // rough max meaningful velocity
                    GridInitialisation(vMax);
                    InitialiseProbabilitiesFromGrid(vMax);
                    break;
                default:
                    throw new ArgumentException("Invalid initialisation type");
            }

            switch(referenceTimeType)
            {
                case EReferenceTime.FirstEvent:
                    reference_time = events.Min(e => e.timestamp); // Use the timestamp of the first event as the reference time
                    break;
                case EReferenceTime.LastEvent:
                    reference_time = events.Max(e => e.timestamp); // Use the timestamp of the last event as the reference time
                    break;
                case EReferenceTime.Midpoint:
                    double maxTimestamp = events.Max(e => e.timestamp);
                    double minTimestamp = events.Min(e => e.timestamp);
                    reference_time = (maxTimestamp + minTimestamp) / 2; // Use the midpoint between the earliest and latest event timestamps as the reference time
                    break;
                default:
                    throw new ArgumentException("Invalid reference time type");
            }
        }

        public SegmentationSet(int[] cameraDimensions, List<Event> events, int nClusters, int maxIterations, double step, double lr, 
                                     List<double[]> initialTheta, EReferenceTime referenceTimeType = EReferenceTime.Midpoint, bool probInitByLocation = false)
        {
            double[] initP = new double[nClusters];
            for(int i = 0; i < nClusters; i++) 
            { 
                if(probInitByLocation)
                {
                    initP[i] = 0.1 / (nClusters-1); // Start with low uniform probabilities if we will initialize based on location
                }
                else
                {
                    initP[i] = 1.0 / nClusters; // Initialize probabilities to be uniform across clusters
                }
            } 
            this.cameraDimensions = cameraDimensions;
            this.events = events.Select(e => new ClusteredEvent(e.timestamp, e.x, e.y, e.polarity, (double[])initP.Clone())).ToList();
            this.nClusters = nClusters;
            this.maxIterations = maxIterations;
            this.step = step;
            this.lr = lr;
            this.Theta = initialTheta ?? new List<double[]>();
            
            switch(referenceTimeType)
            {
                case EReferenceTime.FirstEvent:
                    reference_time = events.Min(e => e.timestamp); // Use the timestamp of the first event as the reference time
                    break;
                case EReferenceTime.LastEvent:
                    reference_time = events.Max(e => e.timestamp); // Use the timestamp of the last event as the reference time
                    break;
                case EReferenceTime.Midpoint:
                    double maxTimestamp = events.Max(e => e.timestamp);
                    double minTimestamp = events.Min(e => e.timestamp);
                    reference_time = (maxTimestamp + minTimestamp) / 2; // Use the midpoint between the earliest and latest event timestamps as the reference time
                    break;
                default:
                    throw new ArgumentException("Invalid reference time type");
            }

            if(probInitByLocation)
            {
                double[] clusterBoundaries = new double[nClusters];
                for(int n =0; n < nClusters; n++)
                {
                    clusterBoundaries[n] = (Math.Min(cameraDimensions[0], cameraDimensions[1]) * (n+1)) / nClusters; // Define boundaries for each cluster based on x coordinate
                }

                // If initial probabilities should be set based on spatial location, assign each event to the cluster corresponding to its x coordinate
                double dist = 0.0;
                for(int i = 0; i < this.events.Count; i++)
                {
                    dist = Math.Sqrt(this.events[i].x * this.events[i].x + this.events[i].y * this.events[i].y);
                    for(int n = 0; n < nClusters; n++)
                    {
                        if(this.events[i].x < clusterBoundaries[n])
                        {
                            this.events[i].ClusterProbabilities[n] = 0.9; // Assign full probability to the corresponding cluster
                            break;
                        }
                    }
                }
            }
        }

        #region Motion Parameter Initialisation

        private void ZeroInitialiation()
        {
            // Initialize theta for each cluster with zero motion parameters
            for (int i = 0; i < nClusters; i++)
            {
                Theta.Add(new double[] { 0, 0 }); // Initialize vx, vy to zero for all clusters
            }
        }

        private void RandomInitialiation()
        {
            // Initialize theta for each cluster with random values
            Random rand = new Random();
            Theta.Add(new double[] { 0, 0 }); // Initialize first cluster with zero motion parameters
            for (int i = 1; i < nClusters; i++)
            {
                Theta.Add(new double[] { rand.NextDouble() * 1 - 0.5, rand.NextDouble() * 2 - 0.5 }); // Random vx, vy in range [-1, 1]
            }
        }

        private void OptimisedInitialiation()
        {
            // Start by randomly initializing theta for each cluster
            RandomInitialiation();

            // initialize probabilities based on splitting out the events based on their spatial location
            for(int i = 0; i < events.Count; i++)
            {
                int clusterIdx = events[i].x / (cameraDimensions[0] / nClusters); // Assign cluster based on x coordinate
                if(clusterIdx >= nClusters) { clusterIdx = nClusters - 1; } // Handle edge case for max x coordinate
                events[i].ClusterProbabilities[clusterIdx] = 1.0-(0.01*nClusters); // highest probability for assigned cluster
                for(int j = 0; j < nClusters; j++)
                {
                    if(j != clusterIdx)
                    {
                        events[i].ClusterProbabilities[j] = 0.01; // small probability for other clusters
                    }
                }
            }

            // run gradient ascent for each step size to find better initial motion parameters for each cluster
            double[] stepSizes = new double[] { 2,1,0.5,0.1}; // Example step sizes for grid search
            int maxIterations = 3; // Number of iterations for each step size
            for (int clusterIdx = 0; clusterIdx < nClusters; clusterIdx++)
            {
                foreach (double step in stepSizes)
                {
                    for (int iter = 0; iter < maxIterations; iter++)
                    {
                        // Calculate the gradient of the variance with respect to the motion parameters for the current cluster
                        double[] gradient = SegmentationUtilities.CalculateGradient(step, Theta, clusterIdx, cameraDimensions, events, reference_time);

                        // Update the motion parameters for the current cluster using the calculated gradient
                        Theta[clusterIdx][0] += gradient[0]; // Update vx
                        Theta[clusterIdx][1] += gradient[1]; // Update vy
                    }   
                }
            }
        }

        private void GridInitialisation(double vMax)
        {
            int gridSize = (int)Math.Ceiling(Math.Sqrt(nClusters));
            int idx = 0;
            Theta.Clear();

            for (int i = 0; i < gridSize && idx < nClusters; i++)
            {
                for (int j = 0; j < gridSize && idx < nClusters; j++)
                {
                    double vx = -vMax + (2.0 * vMax * i / Math.Max(gridSize - 1, 1));
                    double vy = -vMax + (2.0 * vMax * j / Math.Max(gridSize - 1, 1));
                    Theta.Add(new double[] { vx, vy });
                    idx++;
                }
            }
        }

        private void InitialiseProbabilitiesFromGrid(double vMax)
        {
            int gridSize = (int)Math.Ceiling(Math.Sqrt(nClusters));
            
            for (int i = 0; i < events.Count; i++)
            {
                double[] probs = new double[nClusters];
                double sumProbs = 0;

                for (int k = 0; k < nClusters; k++)
                {
                    // Score each cluster by how well its velocity matches
                    // the event's apparent motion (rough estimate from position)
                    double normX = (double)events[i].x / cameraDimensions[0] - 0.5; // -0.5 to 0.5
                    double normVx = Theta[k][0] / vMax; // -1 to 1

                    // Events more likely to belong to clusters with similar motion direction
                    double score = Math.Exp(-2.0 * Math.Pow(normX - normVx, 2));
                    probs[k] = score;
                    sumProbs += score;
                }

                for (int k = 0; k < nClusters; k++)
                    events[i].ClusterProbabilities[k] = probs[k] / sumProbs;
            }
        }

        #endregion
    }
}