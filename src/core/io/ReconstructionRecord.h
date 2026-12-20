#pragma once

#include "core/config/AppConfig.h"
#include "core/common/SliceGeometry.h"
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QSaveFile>
#include <mutex>
#include <stdexcept>

namespace ct {
inline std::mutex &reconstructionRecordMutex() { static std::mutex mutex; return mutex; }
// Read/merge/atomic replace: workers and UI must preserve each other's sections.
inline void updateReconstructionRecord(const QString &path, const QJsonObject &patch)
{
    const std::lock_guard<std::mutex> lock(reconstructionRecordMutex());
    QJsonObject record;
    QFile existing(path);
    if (existing.exists()) {
        if (!existing.open(QIODevice::ReadOnly)) throw std::runtime_error("Cannot read reconstruction record.");
        QJsonParseError error;
        const auto doc = QJsonDocument::fromJson(existing.readAll(), &error);
        if (error.error != QJsonParseError::NoError || !doc.isObject())
            throw std::runtime_error("Invalid reconstruction record; original preserved.");
        record = doc.object();
        existing.close();
    }
    // QTemporaryFile cannot clean up after a forced process exit. Only
    // register a store created by an actively running automatic Mosaic job.
    if (patch.contains("MOSAIC_TEMP_STORE") &&
        (record.value("STATUS")!="running" || record.value("JOB_SOURCE")!="CT_ACQUISITION" ||
         record.value("MOSAIC_EXPERIMENT_ID").toString().isEmpty() ||
         record.value("MOSAIC_INPUT_SHA256").toString().isEmpty())) return;
    if (patch.contains("STATUS")) record.remove("MOSAIC_TEMP_STORE");
    // A retry must not inherit a previous run's correction plan. Leave
    // records without ring removal unchanged, including Mosaic tile jobs.
    if (patch.contains("STARTED_AT") && patch.value("STATUS").toString() == "running")
        record.remove("RING_REMOVAL");
    for (auto i = patch.begin(); i != patch.end(); ++i) record[i.key()] = i.value();
    record["TYPE"] = "CT_STREAM_RECON_JOB";
    record["VERSION"] = 2;
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile file(path);
    const auto bytes = QJsonDocument(record).toJson();
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
        throw std::runtime_error(("Cannot atomically save reconstruction record: " + path + ": " + file.errorString()).toStdString());
}

inline QString reconstructionRecordPath(const AppConfig &c)
{
    if (c.io.saveDir.trimmed().isEmpty()) throw std::runtime_error("Reconstruction output directory is empty.");
    return QDir(c.io.saveDir).filePath("reconstruction.json");
}

inline void beginReconstructionRecord(const AppConfig &c)
{
    const auto path = reconstructionRecordPath(c);
    QJsonObject patch{{"STATUS", "running"}, {"STARTED_AT", QDateTime::currentDateTime().toString(Qt::ISODateWithMs)},
                      {"PROJECTION_DIR", c.io.watchDir}, {"OUTPUT_DIR", c.io.saveDir}};
    // A queue record already contains the user's requested SETTINGS. Direct
    // reconstruction also gets a request snapshot before any COR/geometry edits.
    if (!QFile::exists(path)) patch["SETTINGS"] = QJsonObject{{"RECON_CONFIG", c.toJsonObject()}};
    updateReconstructionRecord(path, patch);
}

inline void recordActualReconstructionParameters(const AppConfig &c)
{
    updateReconstructionRecord(reconstructionRecordPath(c),
        {{"ACTUAL_PARAMETERS", c.toJsonObject()},
         {"SLICE_COORDINATE_SYSTEM", sliceGeometry::coordinateSystem}});
}

inline void finishReconstructionRecord(const AppConfig &c, const QString &status, const QString &message = {})
{
    const QString finished = QDateTime::currentDateTime().toString(Qt::ISODateWithMs);
    updateReconstructionRecord(reconstructionRecordPath(c),
        {{"STATUS", status}, {"FINISHED_AT", finished},
         {"RESULT", QJsonObject{{"STATUS", status}, {"FINISHED_AT", finished},
                                {"ERROR_MESSAGE", message}, {"RECON_METHOD", toString(c.io.reconMethod)}}}});
}
} // namespace ct
