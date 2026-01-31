#include "Hooks.h"
#include "Papyrus.h"
#include "ReplacerManager.h"

using namespace PAR;

namespace
{
	spdlog::level::level_enum ParseLogLevel(std::string_view value)
	{
		auto lower = std::string{ value };
		std::ranges::transform(lower, lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

		if (lower == "trace")
			return spdlog::level::trace;
		if (lower == "debug")
			return spdlog::level::debug;
		if (lower == "info")
			return spdlog::level::info;
		if (lower == "warn" || lower == "warning")
			return spdlog::level::warn;
		if (lower == "error")
			return spdlog::level::err;
		if (lower == "critical")
			return spdlog::level::critical;
		if (lower == "off")
			return spdlog::level::off;

		return spdlog::level::info;
	}

	std::optional<spdlog::level::level_enum> GetLogLevelOverride()
	{
		// 1) Environment variable (useful for dev/launchers)
		if (const char* env = std::getenv("PAR_LOG_LEVEL")) {
			return ParseLogLevel(env);
		}

		// 2) INI file (easy to toggle for end-users)
		// Path is relative to Skyrim install root.
		const std::filesystem::path iniPath{ "Data\\SKSE\\Plugins\\PartialAnimationReplacer.ini" };
		if (!std::filesystem::exists(iniPath)) {
			return std::nullopt;
		}

		std::ifstream in{ iniPath };
		if (!in.is_open()) {
			return std::nullopt;
		}

		std::string line;
		while (std::getline(in, line)) {
			// strip comments
			if (const auto pos = line.find_first_of(";#"); pos != std::string::npos) {
				line.erase(pos);
			}
			Util::trim(line);
			if (line.empty()) {
				continue;
			}

			const auto eq = line.find('=');
			if (eq == std::string::npos) {
				continue;
			}

			auto key = line.substr(0, eq);
			auto val = line.substr(eq + 1);
			Util::trim(key);
			Util::trim(val);
			std::ranges::transform(key, key.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

			if (key == "loglevel") {
				return ParseLogLevel(val);
			}
		}

		return std::nullopt;
	}
}

void InitializeLog([[maybe_unused]] spdlog::level::level_enum a_level = spdlog::level::info)
{
#ifndef NDEBUG
	auto sink = std::make_shared<spdlog::sinks::msvc_sink_mt>();
#else
	auto path = logger::log_directory();
	if (!path) {
		util::report_and_fail("Failed to find standard logging directory"sv);
	}

	*path /= std::format("{}.log"sv, Plugin::NAME);
	auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(path->string(), true);
#endif

	auto level = a_level;
	if (const auto overrideLevel = GetLogLevelOverride()) {
		level = *overrideLevel;
	}

	auto log = std::make_shared<spdlog::logger>("global log"s, std::move(sink));
	log->set_level(level);
	log->flush_on(spdlog::level::info);

	spdlog::set_default_logger(std::move(log));
	spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] [%t] [%s:%#] %v");
	spdlog::info("Log level set to {}"sv, spdlog::level::to_string_view(level));
}


void Listener(SKSE::MessagingInterface::Message* message) noexcept
{
	if (message->type == SKSE::MessagingInterface::kDataLoaded) {
		ReplacerManager::Init();
	}
}

extern "C" DLLEXPORT bool SKSEAPI SKSEPlugin_Load(const SKSE::LoadInterface* a_skse)
{
	InitializeLog();
	logger::info("Loaded plugin {} {}", Plugin::NAME, Plugin::VERSION.string());
	SKSE::Init(a_skse);

	Hooks::Install();

	if (const auto messaging{ SKSE::GetMessagingInterface() }; !messaging->RegisterListener(Listener))
		return false;

	const auto papyrus = SKSE::GetPapyrusInterface();
	papyrus->Register(Papyrus::RegisterFunctions);

	return true;
}

extern "C" DLLEXPORT constinit auto SKSEPlugin_Version = []() noexcept {
	SKSE::PluginVersionData v;
	v.PluginName(Plugin::NAME.data());
	v.PluginVersion(Plugin::VERSION);
	v.UsesAddressLibrary(true);
	v.HasNoStructUse();
	return v;
}();

extern "C" DLLEXPORT bool SKSEAPI SKSEPlugin_Query(const SKSE::QueryInterface*, SKSE::PluginInfo* pluginInfo)
{
	pluginInfo->name = SKSEPlugin_Version.pluginName;
	pluginInfo->infoVersion = SKSE::PluginInfo::kVersion;
	pluginInfo->version = SKSEPlugin_Version.pluginVersion;
	return true;
}