using System;
using System.IO;

namespace MGroup.FEM.Structural.Tests.Commons
{
    /// <summary>
    /// Locates the mesh files (e.g. N_AR_1.txt, E_AR_1.txt) inside the repository,
    /// so that the examples do not depend on an absolute path of a specific machine.
    /// Starting from the test output directory, it walks up the folder tree until it finds
    /// tests/MGroup.FEM.Structural.Tests/MeshData.
    /// </summary>
    internal static class MeshFileLocator
    {
        public static string GetDirectory()
        {
            var directory = new DirectoryInfo(AppContext.BaseDirectory);
            while (directory != null)
            {
                string candidate = Path.Combine(
                    directory.FullName, "tests", "MGroup.FEM.Structural.Tests", "MeshData");
                if (Directory.Exists(candidate))
                {
                    return candidate;
                }

                directory = directory.Parent;
            }

            throw new DirectoryNotFoundException(
                $"Could not locate the MeshData directory from {AppContext.BaseDirectory}.");
        }

        public static string GetPath(string fileName) => Path.Combine(GetDirectory(), fileName);
    }
}
