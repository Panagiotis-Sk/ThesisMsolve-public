//TODO: remove code that calculates rhs vector components (nodal loads, constraints, etc). It should be moved to dedicated 
//      classes like EquivalentLoadAssembler, so that it can be reused between subdomains of different projects (FEM, IGA, XFEM).
//TODO: same for multiscale
namespace MGroup.MSolve.Discretization.Entities
{
	using System.Collections.Generic;

	using MGroup.MSolve.DataStructures;

	using System;
	using System.Globalization;
	using System.IO;

	public static class NodeDataImporter
	{
		public static double[,] ReadNodeDataFromCSV(string filePath)
		{
			var lines = File.ReadAllLines(filePath);
			int nodeCount = lines.Length;

			double[,] nodeData = new double[nodeCount, 3];

			for (int i = 0; i < nodeCount; i++)
			{
				// Split by comma, semicolon, or whitespace
				string[] parts = lines[i].Trim().Split(new[] { ',', ';', ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);

				double x = double.Parse(parts[2], CultureInfo.InvariantCulture);
				double y = double.Parse(parts[3], CultureInfo.InvariantCulture);
				double z = double.Parse(parts[4], CultureInfo.InvariantCulture);

				nodeData[i, 0] = x;
				nodeData[i, 1] = y;
				nodeData[i, 2] = z;
			}

			return nodeData;
		}
	}
}
