using Accord.Statistics;
using Accord.Statistics.Distributions.Multivariate;
using Accord.Statistics.Distributions.Univariate;
using MGroup.Stochastic.Bayesian;
using MGroup.Stochastic.Tests.Commons;
using MGroup.Stochastic.Tests.SupportiveClasses;
using System;
using System.Globalization;
using System.IO;
using System.Linq;
using Xunit;

namespace MGroup.Stochastic.Tests
{

	public static class BayesianUpdateCChannelBeamTests
    {
		[Fact]
		public static void FiniteElementModelTest()
		{
            // Parameter order (same as the model): {P_L [N], P_R [N], X_L [mm], X_R [mm]}
            double muP = 147.5, sigmaP = 49.1, muXL = 640, muXR = 978, sigmaX = 33.5;

            // Proposal: Gaussian random walk. Step = std of the load distribution (Silionis & Anyfantis 2023)
            var proposal = new MultivariateNormalDistribution(
                new double[] { muP, muP, muXL, muXR },
                new double[,]
                {
                    { sigmaP * sigmaP, 0, 0, 0 },
                    { 0, sigmaP * sigmaP, 0, 0 },
                    { 0, 0, sigmaX * sigmaX, 0 },
                    { 0, 0, 0, sigmaX * sigmaX }
                });

            // Uniform prior: P in [0, 300] N (covers mu_P +/- 3 sigma_P = [0.2, 294.8] N
            // of the load distribution of Silionis & Anyfantis 2023), X in the loading zones LZ1/LZ2
            var prior = new MultivariateUniformDistribution(
                new double[] { 0, 0, 540, 878 },
                new double[] { 300, 300, 740, 1078 });

            // Load case: xl = 634, Pl = 107.91, xr = 986, Pr = 112.815
            // Measured strains [microstrain]: {exx_L, eyy_L, gxy_L, exx_R, eyy_R, gxy_R}
            var measurementValues = new double[] { -73.9, 21.2, -0.9, -96.9, 26.8, 3.7 };

            // Prediction error model: zero-mean Gaussian, diagonal covariance (heterogeneous WGN).
            // sigma per component = sample std of the prediction error, healthy state
            // (Tsiotas-Niachopetros et al. 2024, Table 2) [microstrain]
            // Order: {exx_L, eyy_L, gxy_L, exx_R, eyy_R, gxy_R}
            var sigmaError = new double[] { 34.35, 10.28, 9.03, 41.00, 11.86, 9.54 };
            var measurementError = sigmaError.Select(s => s * s).ToArray();   // variances (sigma^2)

            var model = new FiniteElementModelCChannelBeamTwoLoadsExample();
            var bayesianInstance = new BayesianUpdate(model.CreateModel, prior, measurementValues, measurementError);
            var sampler = new MetropolisHastings(4, bayesianInstance.PosteriorModel, proposal);
            sampler.initialSample = prior.Mean;   // explicit starting point: centre of the prior
            var stopwatch = System.Diagnostics.Stopwatch.StartNew();   // before GenerateSamples
            var samples = sampler.GenerateSamples(100);
            stopwatch.Stop();
            string csvPath = ChainWriter.WriteCsv(samples, new[] { "P_L [N]", "P_R [N]", "X_L [mm]", "X_R [mm]" }, $"chain_CChannel_N{samples.GetLength(0)}");

            // Run information next to the CSV (same name, .txt)
            var culture = CultureInfo.InvariantCulture;
            File.WriteAllLines(Path.ChangeExtension(csvPath, ".txt"), new[]
            {
                $"samples = {samples.GetLength(0)}",
                $"acceptance rate = {sampler.AcceptanceRate.ToString("F4", culture)}",
                $"initial sample = {string.Join(", ", sampler.initialSample.Select(v => v.ToString(culture)))}",
                $"proposal sigma = P: {sigmaP.ToString(culture)} N, X: {sigmaX.ToString(culture)} mm",
                $"noise sigma [microstrain] = {string.Join(", ", sigmaError.Select(v => v.ToString(culture)))}",
                $"run time = {stopwatch.Elapsed.TotalMinutes.ToString("F1", culture)} min",
            });
            var mean = samples.Mean(0);
            var std = samples.StandardDeviation();
			//Assert.True(Math.Abs(mean - 1353000) < 50000);
			//Assert.True(Math.Abs(std[0] - 100000d) < 20000);
		}
	}
}
