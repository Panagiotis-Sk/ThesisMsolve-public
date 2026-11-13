using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace MGroup.Stochastic.Tests.Commons
{
    /// <summary>
    /// Writes an MCMC chain (one row per iteration, one column per parameter) to a CSV file
    /// in tests/MGroup.Stochastic.Tests/Results, for post-processing outside MSolve (e.g. Matlab).
    /// </summary>
    internal static class ChainWriter
    {
        public static string GetResultsDirectory()
        {
            // MeshData is in tests/MGroup.Stochastic.Tests, so Results goes next to it
            string testsProjectDirectory = Directory.GetParent(MeshFileLocator.GetDirectory()).FullName;
            string resultsDirectory = Path.Combine(testsProjectDirectory, "Results");
            Directory.CreateDirectory(resultsDirectory);
            return resultsDirectory;
        }

        public static string WriteCsv(double[,] samples, string[] columnNames, string fileNamePrefix)
        {
            int numRows = samples.GetLength(0);
            int numColumns = samples.GetLength(1);
            if (columnNames.Length != numColumns)
            {
                throw new ArgumentException("The number of column names must equal the number of parameters.");
            }

            // Timestamp in the file name, so that a new run does not overwrite the previous one
            string fileName = $"{fileNamePrefix}_{DateTime.Now:yyyyMMdd_HHmmss}.csv";
            string path = Path.Combine(GetResultsDirectory(), fileName);

            // InvariantCulture: decimal point '.', regardless of the regional settings of Windows
            var culture = CultureInfo.InvariantCulture;

            // UTF-8 without BOM, so that Matlab reads the first column name correctly
            using (var writer = new StreamWriter(path, false, new UTF8Encoding(false)))
            {
                writer.WriteLine(string.Join(",", columnNames));
                var line = new string[numColumns];
                for (int n = 0; n < numRows; n++)
                {
                    for (int i = 0; i < numColumns; i++)
                    {
                        line[i] = samples[n, i].ToString(culture);
                    }
                    writer.WriteLine(string.Join(",", line));
                }
            }

            return path;
        }
    }
}