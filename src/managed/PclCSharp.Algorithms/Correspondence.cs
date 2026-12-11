using System;

namespace PclCSharp
{
    /// <summary>A model-to-scene correspondence: query index, match index and distance.</summary>
    public sealed class Correspondence
    {
        public Correspondence(int queryIndex, int matchIndex, float distance = float.MaxValue)
        {
            if (queryIndex < 0) throw new ArgumentOutOfRangeException(nameof(queryIndex));
            if (matchIndex < 0) throw new ArgumentOutOfRangeException(nameof(matchIndex));
            if (!(distance >= 0))
                throw new ArgumentOutOfRangeException(nameof(distance));

            QueryIndex = queryIndex;
            MatchIndex = matchIndex;
            Distance = distance;
        }

        public int QueryIndex { get; }
        public int MatchIndex { get; }
        public float Distance { get; }
    }
}
