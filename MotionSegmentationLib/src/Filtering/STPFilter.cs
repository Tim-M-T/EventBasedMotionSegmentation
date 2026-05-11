using System;
using System.Collections.Generic;
using System.Linq;

namespace MotionSegmentationLib
{

    /// <summary>
    /// Result of STP filtering — original event plus its computed synaptic weight.
    /// </summary>
    public record FilteredEvent(Event Source, double EffectiveWeight)
    {
        public Event ScaledEvent => Source; // Polarity/position are discrete; weight is metadata
    }

    /// <summary>
    /// Per-pixel STP state (one synapse per (x, y, polarity) site).
    /// </summary>
    internal record SynapseState(double Resources, double Use, double LastTimestamp);

    /// <summary>
    /// Short-Term Plasticity filter operating independently on each (x, y, polarity) pixel site.
    /// Models synaptic depression (burst suppression) and facilitation (sparse amplification).
    /// </summary>
    public class ShortTermPlasticityFilter
    {
        // STP time constants (in the same unit as Event.Timestamp — assumed microseconds)
        private readonly double _tauDepression;
        private readonly double _tauFacilitation;
        private readonly double _baseUse;
        private readonly double _useIncrement;
        private readonly double _threshold;

        // Independent synapse state per (x, y, polarity) site
        private readonly Dictionary<(int x, int y, int polarity), SynapseState> _synapses = new();

        /// <param name="tauDepression">Resources recovery time constant (default 10,000 µs = 10 ms)</param>
        /// <param name="tauFacilitation">Facilitation decay time constant (default 5,000 µs = 5 ms)</param>
        /// <param name="baseUse">Baseline release probability U₀ (default 0.3)</param>
        /// <param name="useIncrement">Facilitation boost per event (default 0.1)</param>
        /// <param name="threshold">Minimum effective weight to retain an event (default 0.2)</param>
        public ShortTermPlasticityFilter(
            double tauDepression   = 10.000,
            double tauFacilitation =  5.000,
            double baseUse         =  0.3,
            double useIncrement    =  0.1,
            double threshold       =  0.2)
        {
            _tauDepression   = tauDepression;
            _tauFacilitation = tauFacilitation;
            _baseUse         = baseUse;
            _useIncrement    = useIncrement;
            _threshold       = threshold;
        }

        // ── Core STP update for a single synapse ─────────────────────────────

        private (SynapseState next, double effectiveWeight) UpdateSynapse(
            SynapseState state, double timestamp)
        {
            double dt = timestamp - state.LastTimestamp;

            // 1. Recover resources toward 1.0 (depression recovery)
            double r = state.Resources + (1.0 - state.Resources) * (1 - Math.Exp(-dt / _tauDepression));

            // 2. Facilitation decays back toward U₀
            double u = state.Use + (_baseUse - state.Use) * (1 - Math.Exp(-dt / _tauFacilitation));

            // 3. Facilitation boost on this spike
            u += _useIncrement * (1.0 - u);

            // 4. Effective synaptic weight
            double weight = u * r;

            // 5. Consume resources
            r -= weight;

            return (new SynapseState(r, u, timestamp), weight);
        }

        // ── Public API ────────────────────────────────────────────────────────

        /// <summary>
        /// Filter a stream of events. Each (x, y, polarity) pixel maintains its own
        /// independent STP synapse — events are only filtered within the same site.
        /// Events must be in ascending timestamp order (or pass sorted: true).
        /// </summary>
        public IEnumerable<FilteredEvent> Filter(IEnumerable<Event> events, bool sorted = false)
        {
            var stream = sorted ? events : events.OrderBy(e => e.timestamp);

            foreach (var ev in stream)
            {
                var key = (ev.x, ev.y, ev.polarity);

                // Initialise synapse on first visit
                if (!_synapses.TryGetValue(key, out var state))
                    state = new SynapseState(Resources: 1.0, Use: _baseUse, LastTimestamp: ev.timestamp);

                var (nextState, weight) = UpdateSynapse(state, ev.timestamp);
                _synapses[key] = nextState;

                if (weight >= _threshold)
                    yield return new FilteredEvent(ev, weight);
            }
        }

        /// <summary>
        /// Filter events and split the results by polarity.
        /// </summary>
        public (IList<FilteredEvent> Positive, IList<FilteredEvent> Negative)
            FilterByPolarity(IEnumerable<Event> events, bool sorted = false)
        {
            var all = Filter(events, sorted).ToList();
            return (
                all.Where(e => e.Source.IsPositive).ToList(),
                all.Where(e => !e.Source.IsPositive).ToList()
            );
        }

        /// <summary>
        /// Filter events and return separate positive/negative event maps
        /// as 2-D weight grids (indexed [x, y]) representing the last passed weight per pixel.
        /// </summary>
        public (double[,] Positive, double[,] Negative) ToWeightMaps(
            IEnumerable<Event> events, int width, int height, bool sorted = false)
        {
            var pos = new double[width, height];
            var neg = new double[width, height];

            foreach (var fe in Filter(events, sorted))
            {
                if (fe.Source.IsPositive)
                    pos[fe.Source.x, fe.Source.y] = fe.EffectiveWeight;
                else
                    neg[fe.Source.x, fe.Source.y] = fe.EffectiveWeight;
            }

            return (pos, neg);
        }

        /// <summary>Clears all per-pixel synapse state.</summary>
        public void Reset() => _synapses.Clear();

        /// <summary>Number of active synapses (pixels that have seen at least one event).</summary>
        public int ActiveSynapseCount => _synapses.Count;
    }
}

