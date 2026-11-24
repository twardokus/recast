// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
//
// driver_behavior.hpp
//
//
// Licensed under the MIT License.
// Full license text is included at the end of this file.
//
// Overview
//
//	driver_behavior.hpp provides a small C++ model of a human driver for
//	vehicle simulations. Where a simulated vehicle would otherwise brake
//	immediately when a safety warning arrives, this model inserts the human
//	in between: the driver takes a realistic, randomly sampled reaction
//	time that depends on age, alcohol, drowsiness, and phone use, and can
//	be configured to sometimes not act on the warning at all. Every number
//	in the model is taken from a published study, listed under Sources
//	below.
//
// Usage
//
//	This file is designed to be used as a single-header library. Include
//	it normally; no macros or additional files are required:
//
//		# include "driver_behavior.hpp"
//
//	Optional global settings, once at startup:
//
//		driver_behavior::driver::set_seed(12345);
//		driver_behavior::driver::set_warning_ignore_chance(0.2);
//
//	Without set_seed() every run is randomized; with it, runs are
//	reproducible. Without set_warning_ignore_chance() every driver acts on
//	every warning; with 0.2, drivers ignore one in five warnings, which is
//	in the field-measured range (see Sources).
//
//	Create one driver per simulated vehicle. When the vehicle receives a
//	safety warning, call notify_warning(). On each simulation step, brake
//	only while can_brake() returns true. When the hazard clears, call
//	reset():
//
//		driver_behavior::driver target = driver_behavior::driver(
//			45, driver_behavior::alcohol_level::sober,
//			driver_behavior::drowsiness::rested,
//			driver_behavior::phone_use::none
//		);
//
//		target.notify_warning(simulation_time_seconds);
//
//		if (target.can_brake(simulation_time_seconds)) {
//			// apply the brake
//		}
//
//		target.reset();
//
//	All times are in seconds. Invalid numeric inputs are clamped to their
//	documented ranges; nothing in this header throws. Everything is
//	single-threaded.
//
//	Per-driver randomness (for reproducible simulations):
//
//		The four-argument constructor draws from one generator shared by
//		all drivers, so one driver's draws depend on how many draws other
//		drivers made before it. For reproducible multi-vehicle runs, pass a
//		seed to give each driver its own generator, and optionally override
//		the reaction distribution and ignore chance for that driver:
//
//		driver_behavior::reaction_distribution surprise = {};
//		driver_behavior::driver target = driver_behavior::driver(
//			45, driver_behavior::alcohol_level::sober,
//			driver_behavior::drowsiness::rested,
//			driver_behavior::phone_use::none,
//			per_vehicle_seed, surprise, 0.1
//		);
//
// Reaction Model
//
//	When a warning arrives, the driver ignores it entirely with the
//	globally set warning ignore chance. Otherwise, the time between the
//	warning and the driver's brake input is:
//
//		delay = (clamp(lognormal(0.17, 0.44), 0.5, 3.31)
//		        + age_term + phone_term)
//		        * alcohol_factor * drowsiness_factor
//
//	Piece by piece:
//
//		lognormal(0.17, 0.44)
//			The random base reaction time in seconds of an unimpaired
//			driver facing a surprise hazard. The two parameters are
//			fitted to field measurements: median 1.18 s, 85th percentile
//			1.87 s, 95th percentile 2.45 s, 99th percentile 3.31 s.
//
//		clamp(..., 0.5, 3.31)
//			Keeps the random sample inside the fitted distribution's own
//			range: 0.5 s is about the fastest measured brake reaction,
//			and 3.31 s is the distribution's fitted 99th percentile, so
//			only the extreme tails are snapped in.
//
//		age_term
//			+0.00 s under age 30, +0.03 s from 30 to 54, +0.08 s from 55.
//
//		phone_term
//			+0.00 s for none, +0.25 s while talking, +0.30 s while
//			texting.
//
//		alcohol_factor
//			x1.00 sober, x1.10 tipsy, x1.20 drunk, x1.30 heavily drunk.
//
//		drowsiness_factor
//			x1.00 rested, x1.25 drowsy.
//
//	Additive terms model attention costs; multiplicative factors model a
//	general slowdown, so combined impairments compound and can never make
//	a driver faster. The result ranges from 0.5 s at best to about 6.0 s
//	for a heavily drunk, drowsy, texting driver aged 55 or older on the
//	slowest sample.
//
//	Each factor is backed by its study individually, measured against an
//	unimpaired baseline of mostly young adult drivers. With age under 30
//	and every other factor off, the sampled delays match the fitted field
//	distribution at the median, 85th, 95th, and 99th percentiles. The age
//	and talking terms are the studies' measured shifts; the texting term
//	sits between the study's mean and median increases; the alcohol and
//	drowsiness factors are conservative engineering values in line with
//	the cited measurements. The studies tested one factor at a time, so
//	combined factors compounding is a modeling assumption rather than a
//	measured result.
//
// Sources
//
//	Implemented factors:
//
//	* "Revised Monograph on Traffic Flow Theory" chapter 3, Koppa, Federal
//	  Highway Administration, 1997, fits brake reaction times with the
//	  lognormal distribution following Taoka's 1989 method, reports the
//	  surprise parameters 0.17 and 0.44 with the 3.31 s 99th percentile,
//	  and gives a 0.53 s median for fully expected events, supporting the
//	  shape of the random base term, the two parameters, and both clamps
//	  (the Lognormal Distribution of Perception-Reaction Time section and
//	  Table 3.2).
//	* "Effects of uncertainty, transmission type, driver age and gender on
//	  brake reaction and movement time", Warshawsky-Livne and Shinar,
//	  2002, measures perception-reaction time rising from 0.35 s to
//	  0.43 s from the youngest to the oldest group, supporting the age
//	  term (abstract; results, Figure 2).
//	* "A meta-analysis of the effects of cell phones on driver
//	  performance", Caird, Willness, Steel, and Scialfa, 2008, finds phone
//	  conversation adds a mean 0.25 s to reaction time, handheld or hands
//	  free, supporting the talking term (abstract).
//	* "Text Messaging During Simulated Driving", Drews, Yazdani, Godfrey,
//	  Cooper, and Strayer, 2009, measures brake onset while texting rising
//	  0.2 s in the mean (results, Table 1) and 30 percent in the median
//	  (discussion); the +0.30 s texting term lands between the two at
//	  this model's median and never falls below the talking term.
//	* "Reaction times of young alcohol-impaired drivers", Christoforou,
//	  Karlaftis, and Yannis, 2013, measures reaction time growing steadily
//	  with breath alcohol concentration (abstract and Section 5), and "A
//	  Review of the Literature on the Effects of Low Doses of Alcohol on
//	  Driving-Related Skills", Moskowitz and Fiorentino, 2000, shows most
//	  studies finding impairment by BAC 0.05 (executive summary); the
//	  alcohol factors x1.10 to x1.30 are conservative engineering values
//	  in line with both.
//	* "Fatigue, sleep restriction and driving performance", Philip,
//	  Sagaspe, Taillard, and colleagues, 2005, finds sleep restricted
//	  drivers reacting significantly more slowly and making eight times
//	  more lane departures (results, Section 3.3 and Table 2), and
//	  "Fatigue, alcohol and performance impairment", Dawson and Reid,
//	  1997, shows 17 to 24 hours awake impairs performance like BAC 0.05
//	  to 0.10 (the one page piece, p. 235); the drowsiness factor x1.25
//	  is a conservative engineering value placing drowsiness inside the
//	  alcohol factors' range.
//	* Automotive Collision Avoidance System Field Operational Test Final
//	  Program Report, General Motors and NHTSA, 2005, records braking
//	  after 88 percent of shared lane imminent warnings and far fewer of
//	  those resolved by steering (Section 4.5.8.3), so 0.2 is a realistic
//	  upper-end setting for the warning ignore chance.
//
//	Considered and left out:
//
//	* "Effects of uncertainty, transmission type, driver age and gender on
//	  brake reaction and movement time", Warshawsky-Livne and Shinar,
//	  2002, finds no significant gender difference in reaction time
//	  (abstract), so gender is not a model input.
//	* "Passenger and Cell Phone Conversations in Simulated Driving",
//	  Drews, Pasupathi, and Strayer, 2008, finds conversation with a
//	  passenger does not delay braking (abstract), so passengers are not
//	  a factor.
//	* "The impact of music on vehicular performance: A meta-analysis",
//	  Millet, Ahn, and Chattah, 2019, finds detrimental music effects
//	  only for collisions and longitudinal control, not reaction time
//	  (abstract), so music is not a factor.
//
// State Machine
//
//		attentive
//			No pending warning.
//
//		reacting
//			A warning arrived; the sampled reaction delay is running.
//
//		braking
//			The delay elapsed. can_brake() returns true.
//
//		ignoring
//			The driver chose not to act on this warning. can_brake()
//			stays false until reset().
//
//	notify_warning() moves attentive to reacting or ignoring, can_brake()
//	moves reacting to braking once the delay elapsed, and reset() moves
//	any state back to attentive.
//
// Public API
//
//	Everything lives in namespace driver_behavior.
//
//	enum class alcohol_level { sober, tipsy, drunk, heavily_drunk }
//		tipsy is about BAC 0.05, a couple of drinks, the European limit.
//		drunk is about BAC 0.08, the United States limit. heavily_drunk
//		is BAC 0.10 and above.
//
//	enum class drowsiness { rested, drowsy }
//
//	enum class phone_use { none, talking, texting }
//		talking means a phone conversation, handheld or hands free.
//
//	enum class driver_state { attentive, reacting, braking, ignoring }
//
//	Class: driver
//
//		driver(int age_years, alcohol_level alcohol, drowsiness drowsy,
//			phone_use phone)
//			Creates a driver. Age is clamped to [16, 100].
//
//		static void set_seed(std::uint64_t seed)
//			Seeds the shared random number generator so runs are
//			reproducible.
//
//		static void set_warning_ignore_chance(double chance)
//			Sets, for all drivers, the probability of not acting on a
//			warning at all. Clamped to [0.0, 1.0].
//
//		void notify_warning(double current_time)
//			Tells the driver a warning fired. Starts the reaction timer,
//			or moves the driver to ignoring. Does nothing if a warning
//			is already being handled.
//
//		bool can_brake(double current_time)
//			True once the reaction delay elapsed, until reset().
//
//		void reset()
//			Back to attentive. Call when the hazard clears.
//
//		driver_state get_state() const
//		double get_reaction_delay() const
//		int get_age() const
//		alcohol_level get_alcohol() const
//		drowsiness get_drowsiness() const
//		phone_use get_phone() const
//
#ifndef DRIVER_BEHAVIOR_HPP
#define DRIVER_BEHAVIOR_HPP

# include <algorithm>
# include <cstdint>
# include <random>

namespace driver_behavior {
	enum class alcohol_level {
		sober,
		tipsy,
		drunk,
		heavily_drunk
	};
	enum class drowsiness {
		rested,
		drowsy
	};
	enum class phone_use {
		none,
		talking,
		texting
	};
	enum class driver_state {
		attentive,
		reacting,
		braking,
		ignoring
	};

	struct reaction_distribution {
		double log_mean = 0.17;
		double log_std = 0.44;
		double min_seconds = 0.5;
		double max_seconds = 3.31;
	};
}
namespace driver_behavior::detail {
	inline double age_term(int age_years) {
		if (age_years < 30) {
			return 0.0;
		}
		if (age_years < 55) {
			return 0.03;
		}
		return 0.08;
	}
	inline double phone_term(phone_use phone) {
		if (phone == phone_use::talking) {
			return 0.25;
		}
		if (phone == phone_use::texting) {
			return 0.30;
		}
		return 0.0;
	}
	inline double alcohol_factor(alcohol_level alcohol) {
		if (alcohol == alcohol_level::tipsy) {
			return 1.10;
		}
		if (alcohol == alcohol_level::drunk) {
			return 1.20;
		}
		if (alcohol == alcohol_level::heavily_drunk) {
			return 1.30;
		}
		return 1.0;
	}
	inline double drowsiness_factor(drowsiness drowsy) {
		if (drowsy == drowsiness::drowsy) {
			return 1.25;
		}
		return 1.0;
	}
}
namespace driver_behavior {
	class driver final {
		inline static double warning_ignore_chance = 0.0;
		inline static std::mt19937_64 engine = std::mt19937_64(std::random_device()());
		int age = 30;
		alcohol_level alcohol = alcohol_level::sober;
		drowsiness drowsy = drowsiness::rested;
		phone_use phone = phone_use::none;
		driver_state state = driver_state::attentive;
		double warning_timestamp = 0.0;
		double reaction_delay = 0.0;
		bool has_own_engine = false;
		std::mt19937_64 own_engine;
		reaction_distribution distribution = reaction_distribution();
		double own_ignore_chance = -1.0;
		std::mt19937_64& random_engine() {
			return this->has_own_engine ? this->own_engine : driver::engine;
		}
		double ignore_chance() const {
			return this->own_ignore_chance >= 0.0 ? this->own_ignore_chance
				: driver::warning_ignore_chance;
		}
	public:
		driver(
			int age_years,
			alcohol_level alcohol,
			drowsiness drowsy,
			phone_use phone) {
			this->age = std::clamp(age_years, 16, 100);
			this->alcohol = alcohol;
			this->drowsy = drowsy;
			this->phone = phone;
		}
		driver(
			int age_years,
			alcohol_level alcohol,
			drowsiness drowsy,
			phone_use phone,
			std::uint64_t seed,
			reaction_distribution distribution = reaction_distribution(),
			double ignore_chance = -1.0)
			: driver(age_years, alcohol, drowsy, phone) {
			this->has_own_engine = true;
			this->own_engine = std::mt19937_64(seed);
			this->distribution = distribution;
			this->distribution.log_std = std::max(0.0, distribution.log_std);
			this->distribution.min_seconds = std::max(0.0, distribution.min_seconds);
			this->distribution.max_seconds = std::max(
				this->distribution.min_seconds, distribution.max_seconds
			);

			this->own_ignore_chance = ignore_chance < 0.0 ? -1.0
				: std::clamp(ignore_chance, 0.0, 1.0);
		}
		static void set_seed(std::uint64_t seed) {
			driver::engine = std::mt19937_64(seed);
		}
		static void set_warning_ignore_chance(double chance) {
			driver::warning_ignore_chance = std::clamp(chance, 0.0, 1.0);
		}
		void notify_warning(double current_time) {
			if (this->state != driver_state::attentive) {
				return;
			}
			std::uniform_real_distribution<double> uniform = (
				std::uniform_real_distribution<double>(0.0, 1.0)
			);
			if (uniform(this->random_engine()) < this->ignore_chance()) {
				this->state = driver_state::ignoring;
				return;
			}
			std::lognormal_distribution<double> lognormal = (
				std::lognormal_distribution<double>(
					this->distribution.log_mean, this->distribution.log_std
				)
			);
			double base = std::clamp(
				lognormal(this->random_engine()),
				this->distribution.min_seconds, this->distribution.max_seconds
			);
			this->reaction_delay = (
				(base + detail::age_term(this->age) + detail::phone_term(this->phone))
				* detail::alcohol_factor(this->alcohol)
				* detail::drowsiness_factor(this->drowsy)
			);
			this->warning_timestamp = current_time;
			this->state = driver_state::reacting;
		}
		bool can_brake(double current_time) {
			if (this->state == driver_state::reacting) {
				if (current_time - this->warning_timestamp >= this->reaction_delay) {
					this->state = driver_state::braking;
				}
			}
			return this->state == driver_state::braking;
		}
		void reset() {
			this->state = driver_state::attentive;
			this->warning_timestamp = 0.0;
			this->reaction_delay = 0.0;
		}
		driver_state get_state() const {
			return this->state;
		}
		double get_reaction_delay() const {
			return this->reaction_delay;
		}
		int get_age() const {
			return this->age;
		}
		alcohol_level get_alcohol() const {
			return this->alcohol;
		}
		drowsiness get_drowsiness() const {
			return this->drowsy;
		}
		phone_use get_phone() const {
			return this->phone;
		}
	};
}

#endif

// MIT License
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
