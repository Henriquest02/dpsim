/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *********************************************************************************/

#include <dpsim-models/PSSE/Reader.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

namespace CPS::PSSE {
namespace {

/// One report line, shared by reportText() and the logger output so both
/// show identical text.
std::string formatReportEntry(const ReaderReportEntry &entry) {
  std::ostringstream out;
  out << "[" << entry.category << "]";
  if (entry.bus)
    out << " bus=" << entry.bus;
  if (!entry.elementId.empty())
    out << " id='" << entry.elementId << "'";
  if (!entry.parameter.empty())
    out << " " << entry.parameter;
  if (!entry.value.empty())
    out << "=" << entry.value;
  if (!entry.origin.empty())
    out << " origin=" << entry.origin;
  if (!entry.sourceFile.empty())
    out << " file=" << entry.sourceFile;
  if (entry.sourceLine)
    out << ":" << entry.sourceLine;
  if (!entry.note.empty())
    out << " -- " << entry.note;
  return out.str();
}

spdlog::level::level_enum logLevelFor(const ReaderReportEntry &entry) {
  if (entry.category == "warning")
    return spdlog::level::warn;
  if (entry.category == "override" || entry.category == "regularization")
    return spdlog::level::info;
  return spdlog::level::debug; // source, derived
}

} // namespace

void Reader::setLogger(CPS::Logger::Log log) { mLog = std::move(log); }

void Reader::enableLogging(const std::string &name,
                           CPS::Logger::Level fileLevel,
                           CPS::Logger::Level cliLevel) {
  mLog = CPS::Logger::get(name, fileLevel, cliLevel);
}

void Reader::logReport() const {
  if (!mLog)
    return;
  mLog->info("PSS/E Reader: {}", summary());
  for (const auto &entry : mReport)
    mLog->log(logLevelFor(entry), "{}", formatReportEntry(entry));
  for (const auto &warning : mWarnings)
    mLog->warn("{}", warning);
}

void Reader::addReport(ReaderReportEntry entry) {
  if (mLog)
    mLog->log(logLevelFor(entry), "{}", formatReportEntry(entry));
  mReport.push_back(std::move(entry));
}

void Reader::reportControllerOverrideSources(
    int bus, const std::string &machineId,
    const std::vector<std::string> &sourceModels,
    const std::string &replacement, const std::string &replacementBasis) {
  const auto models = dynamicModelsForGenerator(bus, machineId);
  for (const auto &model : models) {
    if (std::find(sourceModels.begin(), sourceModels.end(), model.model) ==
        sourceModels.end())
      continue;

    const std::string sourceFile = model.source == "DYD" ? mDydFile : mDyrFile;
    const std::string note = "In-service source controller " + model.model +
                             " is explicitly " + "replaced by " + replacement +
                             " using study basis '" + replacementBasis +
                             "'. This is an auditable approximation, not an " +
                             "assertion that the source and DPSim controller "
                             "equations are identical.";

    // A stable length-prefixed key avoids ambiguous delimiter collisions and
    // makes repeat override/report calls amortised O(1), instead of rescanning
    // the full (and potentially very large) report vector for every controller.
    std::string key = std::to_string(bus) + "|";
    const auto appendKeyPart = [&](const std::string &part) {
      key += std::to_string(part.size());
      key += ':';
      key += part;
    };
    appendKeyPart(normalizeId(machineId));
    appendKeyPart("source controller");
    appendKeyPart(model.model);
    appendKeyPart(model.source);
    appendKeyPart(sourceFile);
    key += std::to_string(model.sourceLine) + "|";
    appendKeyPart(note);
    if (mReportedSourceControllerOverrides.insert(std::move(key)).second) {
      addReport({"override", bus, machineId, "source controller", model.model,
                 model.source, sourceFile, model.sourceLine, note});
      mWarnings.push_back("Bus " + std::to_string(bus) + " machine '" +
                          machineId + "': " + note);
    }
  }
}

std::string Reader::reportText() const {
  std::ostringstream out;
  out << "PSS/E Reader report\n" << summary() << "\n";
  for (const auto &entry : mReport)
    out << formatReportEntry(entry) << "\n";
  for (const auto &warning : mWarnings)
    out << "[warning] " << warning << "\n";
  return out.str();
}

std::string Reader::summary() const {
  const auto activeCount = [](const auto &records) {
    return static_cast<std::size_t>(
        std::count_if(records.begin(), records.end(),
                      [](const auto &record) { return record.status != 0; }));
  };
  const auto activeDydCount = static_cast<std::size_t>(std::count_if(
      mDydModels.begin(), mDydModels.end(),
      [](const DydModelData &record) { return record.inService; }));
  const auto activeDydLoadCount = static_cast<std::size_t>(std::count_if(
      mDydLoadModels.begin(), mDydLoadModels.end(),
      [](const DydLoadModelData &record) { return record.inService; }));
  const auto generatorDyrCount = [&]() {
    std::size_t count = 0;
    for (const auto &entry : mDyrByMachine)
      count += entry.second.size();
    return count;
  }();
  std::ostringstream s;
  s << "PSS/E RAW v" << mRawVersion << " | Sbase=" << mBaseMVA
    << " MVA | f=" << mFrequencyHz << " Hz" << " | buses=" << mBuses.size()
    << " loads=" << mLoads.size() << " (in-service=" << activeCount(mLoads)
    << ")" << " generators=" << mGenerators.size()
    << " (in-service=" << activeCount(mGenerators) << ")"
    << " fixedShunts=" << mFixedShunts.size()
    << " (in-service=" << activeCount(mFixedShunts) << ")"
    << " branches=" << mBranches.size()
    << " (in-service=" << activeCount(mBranches) << ")"
    << " transformers=" << mTransformers.size()
    << " (in-service=" << activeCount(mTransformers) << ")";
  if (!mThreeWindingTransformers.empty())
    s << " transformers3W=" << mThreeWindingTransformers.size()
      << " (in-service=" << activeCount(mThreeWindingTransformers) << ")";
  s << " DYR=" << mDynamicModels.size() << " (generator=" << generatorDyrCount
    << ", load=" << mDyrLoadModels.size()
    << ", unassigned=" << mUnassignedDynamicModels.size() << ")"
    << " DYD=" << (mDydModels.size() + mDydLoadModels.size())
    << " (generator=" << mDydModels.size()
    << ", load-characteristic=" << mDydLoadModels.size()
    << "; in-service=" << (activeDydCount + activeDydLoadCount) << ")";
  return s.str();
}

} // namespace CPS::PSSE
