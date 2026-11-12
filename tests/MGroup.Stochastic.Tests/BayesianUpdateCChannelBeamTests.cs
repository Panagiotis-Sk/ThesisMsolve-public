using Accord.Statistics;
using Accord.Statistics.Distributions.Multivariate;
using Accord.Statistics.Distributions.Univariate;
using MGroup.Stochastic.Bayesian;
using MGroup.Stochastic.Tests.SupportiveClasses;
using System;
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

            // Proposal: load moments from the paper
            var proposal = new MultivariateNormalDistribution(
                new double[] { muP, muP, muXL, muXR },
                new double[,]
                {
                    { sigmaP * sigmaP, 0, 0, 0 },
                    { 0, sigmaP * sigmaP, 0, 0 },
                    { 0, 0, sigmaX * sigmaX, 0 },
                    { 0, 0, 0, sigmaX * sigmaX }
                });

            // Uniform prior on mu +/- 3 sigma (covers ~99.7% of the load distribution of the paper)
            var prior = new MultivariateUniformDistribution(
                new double[] { muP - 3 * sigmaP, muP - 3 * sigmaP, 540, 878 },
                new double[] { muP + 3 * sigmaP, muP + 3 * sigmaP, 740, 1078 });

            // Load case: xl = 634, Pl = 107.91, xr = 986, Pr = 112.815
            // Measured strains [microstrain]: {exx_L, eyy_L, exy_L, exx_R, eyy_R, exy_R}
            var measurementValues = new double[] { -73.9, 21.2, -0.9, -96.9, 26.8, 3.7 };

            // Measurement error: sigma = 5% of each measurement, given as variance (sigma^2)
            var measurementError = measurementValues.Select(m => Math.Pow(0.05 * m, 2)).ToArray();

            var model = new FiniteElementModelCChannelBeamTwoLoadsExample();
            var bayesianInstance = new BayesianUpdate(model.CreateModel, prior, measurementValues, measurementError);
            var sampler = new MetropolisHastings(4, bayesianInstance.PosteriorModel, proposal);
            sampler.initialSample = prior.Mean;   // explicit starting point: centre of the prior
            var samples = sampler.GenerateSamples(1000);
			var mean = samples.Mean(0);
			var std = samples.StandardDeviation();
			//Assert.True(Math.Abs(mean - 1353000) < 50000);
			//Assert.True(Math.Abs(std[0] - 100000d) < 20000);
		}
	}
}
