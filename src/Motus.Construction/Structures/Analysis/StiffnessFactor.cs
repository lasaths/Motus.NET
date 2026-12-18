namespace Motus.Construction.Structures;

public enum MatrixStorage { Dense, Sparse }

/// <summary>Lower triangle only. Sparse elimination updates the active column clique in ascending index order.</summary>
internal sealed class StiffnessFactor
{
    readonly double[,]? dense;
    readonly SortedDictionary<int, double>[] columns;
    readonly double[] diagonal;

    public StiffnessFactor(int n, MatrixStorage storage)
    {
        if (!Enum.IsDefined(storage)) throw new ArgumentOutOfRangeException(nameof(storage));
        diagonal = new double[n];
        if (storage == MatrixStorage.Dense) dense = new double[n, n];
        columns = dense is null ? Enumerable.Range(0, n).Select(_ => new SortedDictionary<int, double>()).ToArray()
            : Array.Empty<SortedDictionary<int, double>>();
    }

    public double this[int i, int j] => dense is not null ? dense[i,j]
        : i == j ? diagonal[j] : columns[j].GetValueOrDefault(i);

    public void Add(int i, int j, double value)
    {
        if (i < j || value == 0) return;
        if (dense is not null) dense[i,j] += value;
        else if (i == j) diagonal[j] += value;
        else columns[j][i] = this[i,j] + value;
    }

    public int Factorise(out double minRatio)
    {
        if (dense is not null)
            return FrameKernel.Cholesky(dense, (_, d) => 1e-10 * Math.Abs(d), out minRatio);
        minRatio = 1;
        var original = (double[])diagonal.Clone();
        for (int j = 0; j < columns.Length; j++)
        {
            var pivot = diagonal[j];
            if (original[j] > 0) minRatio = Math.Min(minRatio, pivot / original[j]);
            if (!(pivot > 1e-10 * Math.Abs(original[j])) || !double.IsFinite(pivot)) return j;
            diagonal[j] = Math.Sqrt(pivot);
            var rows = columns[j].Keys.ToArray();
            foreach (var i in rows) columns[j][i] /= diagonal[j];
            for (var k = 0; k < rows.Length; k++)
            {
                var i = rows[k];
                var v = columns[j][i];
                for (var h = 0; h <= k; h++)
                    Add(i, rows[h], -v * columns[j][rows[h]]);
            }
        }
        return -1;
    }

    public double[] Solve(double[] rhs)
    {
        if (dense is not null) return FrameKernel.Solve(dense, rhs);
        var x = (double[])rhs.Clone();
        for (var j = 0; j < x.Length; j++)
        {
            x[j] /= diagonal[j];
            foreach (var (i, v) in columns[j]) x[i] -= v * x[j];
        }
        for (var j = x.Length - 1; j >= 0; j--)
        {
            foreach (var (i, v) in columns[j]) x[j] -= v * x[i];
            x[j] /= diagonal[j];
        }
        return x;
    }
}
