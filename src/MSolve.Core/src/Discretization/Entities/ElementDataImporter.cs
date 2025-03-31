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
	using System.Linq;

	public static class ElementDataImporter
	{
		public static (int[,], int[,]) ReadShell8AndShell6FromCSV(string filePath)
		{
			var lines = File.ReadAllLines(filePath);
			var shell8List = new List<int[]>();
			var shell6List = new List<int[]>();

			foreach (var line in lines)
			{
				string[] parts = line.Trim().Split(new[] { ' ', '\t', ',', ';' }, StringSplitOptions.RemoveEmptyEntries);

				int elementID = (int)double.Parse(parts[1], CultureInfo.InvariantCulture);

				// Read full 8-node definition
				int[] fullNodes = new int[8];
				for (int i = 0; i < 8; i++)
				{
					fullNodes[i] = (int)double.Parse(parts[i + 2], CultureInfo.InvariantCulture);
				}

				var uniqueNodes = new HashSet<int>(fullNodes);
				if (uniqueNodes.Count < 8) // Shell6
				{
					// Remove node 4 and 7 (zero-based index 3 and 6)
					var shell6Nodes = new int[] {
						elementID,
						fullNodes[0], fullNodes[1], fullNodes[2],
						fullNodes[4], fullNodes[5], fullNodes[7]
					};
					shell6List.Add(shell6Nodes);
				}
				else // Shell8
				{
					var shell8Nodes = new int[9];
					shell8Nodes[0] = elementID;
					for (int i = 0; i < 8; i++) shell8Nodes[i + 1] = fullNodes[i];
					shell8List.Add(shell8Nodes);
				}
			}

			return (To2DArray(shell8List, 9), To2DArray(shell6List, 7));
		}

		private static int[,] To2DArray(List<int[]> list, int width)
		{
			int[,] array = new int[list.Count, width];
			for (int i = 0; i < list.Count; i++)
				for (int j = 0; j < width; j++)
					array[i, j] = list[i][j];
			return array;
		}
	}
}
