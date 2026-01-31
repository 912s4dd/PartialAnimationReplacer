#include "Replacer.h"

namespace PAR
{
	namespace
	{
		RE::NiMatrix3 IdentityMat()
		{
			RE::NiMatrix3 m{};
			m.entry[0][0] = 1.f;
			m.entry[0][1] = 0.f;
			m.entry[0][2] = 0.f;
			m.entry[1][0] = 0.f;
			m.entry[1][1] = 1.f;
			m.entry[1][2] = 0.f;
			m.entry[2][0] = 0.f;
			m.entry[2][1] = 0.f;
			m.entry[2][2] = 1.f;
			return m;
		}

		RE::NiMatrix3 MulMat(const RE::NiMatrix3& a, const RE::NiMatrix3& b)
		{
			RE::NiMatrix3 out{};
			for (int r = 0; r < 3; ++r) {
				for (int c = 0; c < 3; ++c) {
					out.entry[r][c] =
						a.entry[r][0] * b.entry[0][c] +
						a.entry[r][1] * b.entry[1][c] +
						a.entry[r][2] * b.entry[2][c];
				}
			}
			return out;
		}

		RE::NiPoint3 MulMatVec(const RE::NiMatrix3& m, const RE::NiPoint3& v)
		{
			return RE::NiPoint3{
				m.entry[0][0] * v.x + m.entry[0][1] * v.y + m.entry[0][2] * v.z,
				m.entry[1][0] * v.x + m.entry[1][1] * v.y + m.entry[1][2] * v.z,
				m.entry[2][0] * v.x + m.entry[2][1] * v.y + m.entry[2][2] * v.z
			};
		}

		RE::NiTransform MulTransform(const RE::NiTransform& lhs, const RE::NiTransform& rhs)
		{
			// Match SAF semantics: result = lhs * rhs
			// rot = lhs.rot * rhs.rot
			// pos = lhs.pos + Rotate(lhs.rot, rhs.pos) * lhs.scale
			// scale = lhs.scale * rhs.scale
			RE::NiTransform out{};
			out.rotate = MulMat(lhs.rotate, rhs.rotate);
			out.translate = lhs.translate + (MulMatVec(lhs.rotate, rhs.translate) * lhs.scale);
			out.scale = lhs.scale * rhs.scale;
			return out;
		}

		void MatrixFromEulerYPR(RE::NiMatrix3& matrix, float yaw, float pitch, float roll)
		{
			// Copied from ScreenArcherMenu/SAF conventions.
			// yaw/pitch/roll are radians.
			const float sinX = std::sin(yaw);
			const float cosX = std::cos(yaw);
			const float sinY = std::sin(pitch);
			const float cosY = std::cos(pitch);
			const float sinZ = std::sin(roll);
			const float cosZ = std::cos(roll);

			auto& m = matrix.entry;
			m[0][0] = cosY * cosZ;
			m[1][0] = -cosY * sinZ;
			m[2][0] = sinY;
			m[0][1] = sinX * sinY * cosZ + sinZ * cosX;
			m[1][1] = cosX * cosZ - sinX * sinY * sinZ;
			m[2][1] = -sinX * cosY;
			m[0][2] = sinX * sinZ - cosX * sinY * cosZ;
			m[1][2] = cosX * sinY * sinZ + sinX * cosZ;
			m[2][2] = cosX * cosY;
		}

			void MatrixFromEulerEXYZ(RE::NiMatrix3& matrix, float x, float y, float z)
			{
				// Extrinsic X->Y->Z: v' = Rz * Ry * Rx * v
				const float sx = std::sin(x);
				const float cx = std::cos(x);
				const float sy = std::sin(y);
				const float cy = std::cos(y);
				const float sz = std::sin(z);
				const float cz = std::cos(z);

				RE::NiMatrix3 rx = IdentityMat();
				rx.entry[1][1] = cx;
				rx.entry[1][2] = -sx;
				rx.entry[2][1] = sx;
				rx.entry[2][2] = cx;

				RE::NiMatrix3 ry = IdentityMat();
				ry.entry[0][0] = cy;
				ry.entry[0][2] = sy;
				ry.entry[2][0] = -sy;
				ry.entry[2][2] = cy;

				RE::NiMatrix3 rz = IdentityMat();
				rz.entry[0][0] = cz;
				rz.entry[0][1] = -sz;
				rz.entry[1][0] = sz;
				rz.entry[1][1] = cz;

				matrix = MulMat(MulMat(rz, ry), rx);
			}
	}

	Replacer::Replacer(const ReplacerData& a_raw) :
		_priority(a_raw.priority),
		_frames(a_raw.frames),
		_offsets(a_raw.offsets),
		_limits(a_raw.limits),
		_rotate(a_raw.rotate),
		_translate(a_raw.translate),
		_scale(a_raw.scale)
	{
		for (const auto& [key, ref] : a_raw.refs) {
			_refs[key] = Util::GetFormFromString(ref);
		}

		auto condition = std::make_shared<RE::TESCondition>();
		RE::TESConditionItem** head = std::addressof(condition->head);
		int numConditions = 0;
		for (auto& text : a_raw.conditions) {
			if (text.empty())
				continue;

			if (auto conditionItem = ConditionParser::Parse(text, _refs)) {
				*head = conditionItem;
				head = std::addressof(conditionItem->next);
				numConditions += 1;
			} else {
				logger::info("Aborting condition parsing"sv);
				numConditions = 0;
				break;
			}
		}

		_conditions = numConditions ? condition : nullptr;

		if (not _frames.empty()) {
			for (const auto& override : _frames[0]) {
				_boneset.insert(override.name);
			}
		}

		for (const auto& off : _offsets) {
			_boneset.insert(off.name);
		}

		for (const auto& lim : _limits) {
			_boneset.insert(lim.name);
		}
	}

	ReplacerData Replacer::GetData()
	{
		return ReplacerData{ _priority, _frames, _offsets, _limits, _rotate, _translate, _scale };
	}

	void MatToEulerYXZ(const RE::NiMatrix3& Rot, RE::NiPoint3& angles)
	{
		// Uses extrinsic YXZ (Y applied first) Tait-Bryan angles
		// or equivalently, intrinsic ZXY

		const auto& R = Rot.entry;
		if (R[1][2] <= 0.99999f && R[1][2] >= -0.99999f) {
			// Normal case
			angles.x = std::asin(-R[1][2]);
			angles.y = RE::NiFastATan2(R[0][2], R[2][2]);
			angles.z = RE::NiFastATan2(R[1][0], R[1][1]);
		} else if (R[1][2] < -0.99999f) {
			// Gimbal lock: x = 90 degrees
			angles.x = -RE::NI_HALF_PI;
			angles.y = 0.0f;
			angles.z = RE::NiFastATan2(R[0][1], R[0][0]);
		} else {
			// Gimbal lock: x = -90 degrees
			angles.x = -RE::NI_HALF_PI;
			angles.y = 0.0f;
			angles.z = RE::NiFastATan2(-R[0][1], R[0][0]);
		}
	}

	void EulerYXZToMat(RE::NiMatrix3& Rot, const RE::NiPoint3& angles)
	{
		auto& R = Rot.entry;
		const float cx = std::cos(angles.x), sx = std::sin(angles.x);
		const float cy = std::cos(angles.y), sy = std::sin(angles.y);
		const float cz = std::cos(angles.z), sz = std::sin(angles.z);

		R[0][0] = cy * cz + sx * sy * sz;
		R[0][1] = cz * sx * sy - cy * sz;
		R[0][2] = cx * sy;

		R[1][0] = cx * sz;
		R[1][1] = cx * cz;
		R[1][2] = -sx;

		R[2][0] = cy * sx * sz - cz * sy;
		R[2][1] = cy * cz * sx + sy * sz;
		R[2][2] = cx * cy;
	}

	float Replacer::Saturate(float x, float lo, float hi)
	{
		if (lo >= hi)  // do nothing
			return x;
		const float s = (hi - lo) / 2;
		const float m = (hi + lo) / 2;
		return m + s * std::tanh((x - m) / s);
	}

	void Replacer::Apply(RE::NiAVObject* a_obj) const
	{
		if (not _frames.empty()) {
			const auto& overrides = _frames[0];

			for (const auto& override : overrides) {
				if (const auto node = a_obj->GetObjectByName(override.name)) {
					if (_rotate) {
						node->local.rotate = override.transform.rotate;
					}
					if (_translate) {
						node->local.translate = override.transform.translate;
					}
					if (_scale) {
						node->local.scale = override.transform.scale;
					}
				}
			}
		}

		if (not _offsets.empty()) {
			for (const auto& off : _offsets) {
				if (const auto node = a_obj->GetObjectByName(off.name)) {
					RE::NiTransform delta = off.delta;
					if (!_rotate) {
						delta.rotate = IdentityMat();
					}
					if (!_translate) {
						delta.translate = RE::NiPoint3{ 0.f, 0.f, 0.f };
					}
					if (!_scale) {
						delta.scale = 1.f;
					}
					node->local = MulTransform(node->local, delta);
				}
			}
		}

		for (const auto& lim : _limits) {
			if (const auto node = a_obj->GetObjectByName(lim.name)) {
				if (_rotate) {
					RE::NiPoint3 eulers;
					MatToEulerYXZ(node->local.rotate, eulers);
					for (int i = 0; i < 3; ++i) {
						eulers[i] = Saturate(eulers[i], lim.rotate_low[i], lim.rotate_high[i]);
					}
					EulerYXZToMat(node->local.rotate, eulers);
				}
				if (_translate) {
					for (int i = 0; i < 3; ++i) {
						node->local.translate[i] = Saturate(node->local.translate[i], lim.translate_low[i], lim.translate_high[i]);
					}
				}
				if (_scale) {
					node->local.scale = Saturate(node->local.scale, lim.scale_low, lim.scale_high);
				}
			}
		}
	}

	bool Replacer::Eval(RE::Actor* a_actor) const
	{
		return _conditions != nullptr && _conditions->IsTrue(a_actor, a_actor);
	}

	bool Replacer::IsValid(const std::string& a_file) const
	{
		bool valid = true;

		if (!_conditions) {
			logger::error("{}: must have conditions", a_file);
		}

		if (_frames.empty() && _offsets.empty() && _limits.empty()) {
			logger::error("{}: no frames, offsets, nor limits found", a_file);
			valid = false;
		}

		for (int i = 0; i < _frames.size(); i++) {
			const auto& frame = _frames[i];
			if (frame.empty()) {
				logger::error("{}: no overrides defined in frame at {}", a_file, i);
				valid = false;
			}
			for (const auto& override : frame) {
				if (override.name.empty()) {
					logger::error("{}: override with no node found in frame at {}", a_file, i);
					valid = false;
					break;
				}
			}
		}

		for (const auto& off : _offsets) {
			if (off.name.empty()) {
				logger::error("{}: offset with no node found", a_file);
				valid = false;
				break;
			}
		}

		for (const auto& lim : _limits) {
			if (lim.name.empty()) {
				logger::error("{}: lim with no node found", a_file);
				valid = false;
				break;
			}
		}

		return valid;
	}

	uint64_t Replacer::GetPriority() const
	{
		return _priority;
	}

	const BoneSet& Replacer::GetBoneset() const
	{
		return _boneset;
	}

	// JSON helpers
	void from_json(const json& j, Override& o)
	{
		o.name = j.value("name", "");
		const auto val = j.value("rotate", std::vector<std::vector<float>>{});

		for (int i = 0; i < 3; i++) {
			for (int k = 0; k < 3; k++) {
				o.transform.rotate.entry[i][k] = val[i][k];
			}
		}

		o.transform.translate = RE::NiPoint3{
			j["translate"].value("x", 0.f),
			j["translate"].value("y", 0.f),
			j["translate"].value("z", 0.f)
		};

		o.transform.scale = j.value("scale", 1.f);
	}

	void from_json(const json& j, Offset& o)
	{
		o.name = j.value("name", "");
		o.delta.rotate = IdentityMat();
		o.delta.translate = RE::NiPoint3{ 0.f, 0.f, 0.f };
		o.delta.scale = j.value("scale", 1.f);

		if (j.contains("translate")) {
			o.delta.translate = RE::NiPoint3{
				j["translate"].value("x", 0.f),
				j["translate"].value("y", 0.f),
				j["translate"].value("z", 0.f)
			};
		}

		// Rotation delta
		// - If "rotate_ypr" is provided, treat it as SAM UI (Yaw/Pitch/Roll) degrees.
		// - Else if "rotate_exyz" is provided, treat it as SAM YAML export (extrinsic XYZ) degrees.
		// - Else if "rotate" is provided, treat it as PAR EulerYXZ degrees.
		if (j.contains("rotate_ypr")) {
			const auto arr = j.value("rotate_ypr", std::array<float, 3>{ 0.f, 0.f, 0.f });
			MatrixFromEulerYPR(
				o.delta.rotate,
				RE::deg_to_rad(arr[0]),
				RE::deg_to_rad(arr[1]),
				RE::deg_to_rad(arr[2]));
		} else if (j.contains("rotate_exyz")) {
			const auto arr = j.value("rotate_exyz", std::array<float, 3>{ 0.f, 0.f, 0.f });
			MatrixFromEulerEXYZ(
				o.delta.rotate,
				RE::deg_to_rad(arr[0]),
				RE::deg_to_rad(arr[1]),
				RE::deg_to_rad(arr[2]));
		} else if (j.contains("rotate")) {
			const auto arr = j.value("rotate", std::array<float, 3>{ 0.f, 0.f, 0.f });
			RE::NiPoint3 eulers{ RE::deg_to_rad(arr[0]), RE::deg_to_rad(arr[1]), RE::deg_to_rad(arr[2]) };
			EulerYXZToMat(o.delta.rotate, eulers);
		}
	}

	void to_json(json& j, const Override& o)
	{
		j = json{
			{ "name", o.name },
			{ "rotate", o.transform.rotate.entry },
			{ "translate",
				json{
					{ "x", o.transform.translate.x },
					{ "y", o.transform.translate.y },
					{ "z", o.transform.translate.z },
				} },
			{ "scale", o.transform.scale }
		};
	}

	void to_json(json& j, const Offset& o)
	{
		j = json{
			{ "name", o.name },
			{ "rotate", o.delta.rotate.entry },
			{ "translate",
				json{
					{ "x", o.delta.translate.x },
					{ "y", o.delta.translate.y },
					{ "z", o.delta.translate.z },
				} },
			{ "scale", o.delta.scale }
		};
	}

	void from_json(const json& j, Limit& c)
	{
		constexpr std::array<float, 3> zeros = std::array<float, 3>{ 0.f, 0.f, 0.f };
		c.name = j.value("name", "");
		c.rotate_low = j.value("rotate_low", zeros);
		c.rotate_high = j.value("rotate_high", zeros);
		c.translate_low = j.value("translate_low", zeros);
		c.translate_high = j.value("translate_high", zeros);
		c.scale_low = j.value("scale_low", 0.f);
		c.scale_high = j.value("scale_high", 0.f);

		// Convert degrees to radians
		for (int i = 0; i < 3; ++i) {
			c.rotate_low[i] = RE::deg_to_rad(c.rotate_low[i]);
			c.rotate_high[i] = RE::deg_to_rad(c.rotate_high[i]);
		}
	}

	void to_json(json& j, const Limit& c)
	{
		// Convert radians to degrees
		std::array<float, 3> rotate_low_deg;
		std::array<float, 3> rotate_high_deg;
		for (int i = 0; i < 3; ++i) {
			rotate_low_deg[i] = RE::rad_to_deg(c.rotate_low[i]);
			rotate_high_deg[i] = RE::rad_to_deg(c.rotate_high[i]);
		}

		j = json{
			{ "name", c.name },
			{ "rotate_low", rotate_low_deg },
			{ "rotate_high", rotate_high_deg },
			{ "translate_low", c.translate_low },
			{ "translate_high", c.translate_high },
			{ "scale_low", c.scale_low },
			{ "scale_high", c.scale_high }
		};
	}

	void from_json(const json& j, ReplacerData& r)
	{
		r.priority = j.value("priority", 0);
		r.frames = j.value("frames", std::vector<Frame>{});
		r.offsets = j.value("offsets", std::vector<Offset>{});
		r.limits = j.value("limits", std::vector<Limit>{});
		r.conditions = j.value("conditions", std::vector<std::string>{});
		r.refs = j.value("refs", std::unordered_map<std::string, std::string>{});
		r.rotate = j.value("rotate", true);
		r.translate = j.value("translate", false);
		r.scale = j.value("scale", false);
	}

	void to_json(json& j, const ReplacerData& r)
	{
		j = json{
			{ "priority", r.priority },
			{ "conditions", r.conditions },
			{ "rotate", r.rotate },
			{ "translate", r.translate },
			{ "scale", r.scale },
			{ "refs", r.refs },
			{ "frames", r.frames },
			{ "offsets", r.offsets },
			{ "limits", r.limits }
		};
	}
}
