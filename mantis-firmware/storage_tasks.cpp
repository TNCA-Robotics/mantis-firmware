#include "firmware.h"
#include "command_validation.h"
#include <LittleFS.h>
#include <string.h>
#include <ctype.h>

namespace mantis {
constexpr size_t MaxFileBytes = 8192, FileChunk = 256;
static const char *TemporaryFile = "/.mantis-edit";
enum class EditPhase { Idle, Read, Transform, Write, Commit };
enum class EditKind { Create, Append, Insert, Replace, DeleteLine, Reset };
static struct {
  EditPhase phase = EditPhase::Idle;
  EditKind kind = EditKind::Create;
  File input, output;
  char path[50] = {}, content[MaxFrame + 1] = {}, chunk[FileChunk] = {};
  size_t length = 0, offset = 0, originalLength = 0, begin = 0, end = 0, inserted = 0;
  unsigned line = 0, scanLine = 1, command = 0;
  bool foundBegin = false, foundEnd = false, separator = false;
  char lastByte = 0;
} edit;
static File taskFile;
static LineReceiver taskLine;
static uint32_t taskDataOffset = 0, taskWaitSince = 0, taskDelay = 0;
static uint32_t taskInitialSample = 0;
static int repeats = 0, onlyStep = 0;

static bool validName(const char *name, size_t maximum) {
  size_t length = strlen(name);
  if (!length || length > maximum || name[0] == '.' || strstr(name, "..")) return false;
  for (size_t i = 0; i < length; ++i) {
    unsigned char c = name[i];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.')) return false;
  }
  return true;
}
static bool makePath(const char *name, bool task, char *out, size_t size) {
  if (!validName(name, task ? 24 : 40)) return false;
  return snprintf(out, size, task ? "/%s.mission" : "/%s", name) < int(size);
}
bool storageBusy() { return edit.phase != EditPhase::Idle; }
void storageInit() {
  // Retain the baseline's first-use formatting behavior. Only called at startup.
  state.fsReady = LittleFS.begin(true);
  if (!state.fsReady) event("storage_mount_failed", Error::Io);
  // An interrupted temporary write is not a task and is never executed.
}
static void editFinished(Error result) {
  edit.input.close(); edit.output.close();
  if (result != Error::Ok) LittleFS.remove(TemporaryFile);
  edit.phase = EditPhase::Idle;
  state.storageError = result; state.storageCommand = edit.command;
  event(result == Error::Ok ? "storage_done" : "storage_failed", result, edit.command);
}
static Error beginEdit(const char *path, EditKind kind, unsigned line, const char *content, unsigned command) {
  if (!state.fsReady) return Error::Io;
  if (maintenanceBusy()) return Error::Busy;
  if (strlen(content) > MaxFrame) return Error::TooLarge;
  if (kind != EditKind::Create && kind != EditKind::Reset && (strchr(content, '\n') || strchr(content, '\r'))) return Error::Range;
  bool exists = LittleFS.exists(path);
  if (kind == EditKind::Create && exists) return Error::Exists;
  if (kind != EditKind::Create && kind != EditKind::Reset && !exists) return Error::NotFound;
  snprintf(edit.path, sizeof(edit.path), "%s", path); snprintf(edit.content, sizeof(edit.content), "%s", content);
  edit.kind = kind; edit.line = line; edit.command = command; edit.length = edit.offset = 0;
  edit.originalLength = edit.begin = edit.end = edit.inserted = 0; edit.scanLine = 1;
  edit.foundBegin = line == 1; edit.foundEnd = edit.separator = false; edit.lastByte = 0;
  state.storageError = Error::Ok; state.storageCommand = command;
  if (kind == EditKind::Create || kind == EditKind::Reset) edit.phase = EditPhase::Transform;
  else {
    edit.input = LittleFS.open(path, "r");
    if (!edit.input) return Error::Io;
    if (edit.input.size() > MaxFileBytes) { edit.input.close(); return Error::TooLarge; }
    edit.originalLength = edit.input.size();
    edit.phase = EditPhase::Read;
  }
  return Error::Ok;
}
static Error planEdit() {
  // Find a replacement interval, then stream prefix + inserted text + suffix to the temp file.
  // The original is never changed before rename, including late read/write failures.
  if (edit.kind == EditKind::Create || edit.kind == EditKind::Reset) {
    edit.begin = edit.end = 0;
  } else if (edit.kind == EditKind::Append) {
    edit.begin = edit.end = edit.originalLength;
    edit.separator = edit.originalLength && edit.lastByte != '\n';
  } else {
    if (!edit.line || !edit.foundBegin || (edit.begin == edit.originalLength && edit.kind != EditKind::Insert)) return Error::Range;
    if (edit.kind == EditKind::Insert) edit.end = edit.begin;
    else if (!edit.foundEnd) edit.end = edit.originalLength;
  }
  edit.inserted = edit.kind == EditKind::DeleteLine ? 0 : strlen(edit.content) + 1 + unsigned(edit.separator);
  edit.length = edit.originalLength - (edit.end - edit.begin) + edit.inserted;
  if (edit.length > MaxFileBytes) return Error::TooLarge;
  return Error::Ok;
}
static bool outputChunk(size_t count) {
  size_t filled = 0;
  while (filled < count) {
    size_t position = edit.offset + filled;
    if (position >= edit.begin && position < edit.begin + edit.inserted) {
      size_t index = position - edit.begin;
      if (edit.separator && index == 0) edit.chunk[filled++] = '\n';
      else {
        size_t contentIndex = index - unsigned(edit.separator);
        edit.chunk[filled++] = contentIndex < edit.inserted - 1 - unsigned(edit.separator) ? edit.content[contentIndex] : '\n';
      }
      continue;
    }
    size_t inputOffset = position < edit.begin ? position : edit.end + position - edit.begin - edit.inserted;
    size_t available = position < edit.begin ? edit.begin - position : edit.length - position;
    size_t read = min(available, count - filled);
    if (edit.input.position() != inputOffset && !edit.input.seek(inputOffset)) return false;
    if (edit.input.read(reinterpret_cast<uint8_t *>(edit.chunk + filled), read) != read) return false;
    filled += read;
  }
  return edit.output.write(reinterpret_cast<const uint8_t *>(edit.chunk), count) == count;
}
void storageTick() {
  switch (edit.phase) {
  case EditPhase::Idle: return;
  case EditPhase::Read: {
    size_t remaining = edit.originalLength - edit.offset;
    size_t count = min(FileChunk, remaining);
    if (count && edit.input.read(reinterpret_cast<uint8_t *>(edit.chunk), count) != count) { editFinished(Error::Io); return; }
    for (size_t i = 0; i < count; ++i) {
      if (edit.chunk[i] == '\n') {
        if (edit.scanLine == edit.line) { edit.end = edit.offset + i + 1; edit.foundEnd = true; }
        if (++edit.scanLine == edit.line) { edit.begin = edit.offset + i + 1; edit.foundBegin = true; }
      }
    }
    if (count) edit.lastByte = edit.chunk[count - 1];
    edit.offset += count;
    if (count == remaining) edit.phase = EditPhase::Transform;
    return;
  }
  case EditPhase::Transform: {
    Error result = planEdit(); if (result != Error::Ok) { editFinished(result); return; }
    edit.output = LittleFS.open(TemporaryFile, "w");
    if (!edit.output) { editFinished(Error::Io); return; }
    edit.offset = 0; edit.phase = EditPhase::Write; return;
  }
  case EditPhase::Write: {
    size_t count = min(FileChunk, edit.length - edit.offset);
    if (count && !outputChunk(count)) { editFinished(Error::Io); return; }
    edit.offset += count;
    if (edit.offset == edit.length) { edit.output.flush(); edit.output.close(); edit.phase = EditPhase::Commit; }
    return;
  }
  case EditPhase::Commit:
    // LittleFS rename replaces the old file atomically; never truncate the original first.
    editFinished(LittleFS.rename(TemporaryFile, edit.path) ? Error::Ok : Error::Io); return;
  }
}
static Error readFilePage(const char *path, JsonObjectConst command, JsonDocument &out) {
  File file = LittleFS.open(path, "r"); if (!file) return Error::NotFound;
  int offset = 0;
  if (command.containsKey("offset")) { Error e = integerField(command, "offset", 0, MaxFileBytes, offset); if (e != Error::Ok) return e; }
  if (file.size() > MaxFileBytes) return Error::TooLarge;
  if (offset > int(file.size()) || !file.seek(offset)) return Error::Range;
  char buffer[513]; size_t count = min(size_t(512), file.size() - offset);
  if (file.read(reinterpret_cast<uint8_t *>(buffer), count) != count) return Error::Io;
  buffer[count] = 0; out["name"] = const_cast<char *>(path + 1); out["content"] = buffer; // Copy stack strings into JSON pool.
  out["offset"] = offset; out["next"] = offset + count; out["eof"] = offset + count == file.size();
  return Error::Ok;
}
static Error readLine(const char *path, unsigned wanted, JsonDocument &out) {
  File file = LittleFS.open(path, "r"); if (!file) return Error::NotFound;
  if (file.size() > MaxFileBytes) return Error::TooLarge;
  // At most one bounded file; this read-only maintenance operation is admitted only while idle.
  LineReceiver line; unsigned number = 0;
  while (file.available()) {
    char c = char(file.read()); FrameResult result = line.push(c);
    if (result == FrameResult::TooLong || result == FrameResult::InvalidByte) return Error::TooLarge;
    if (c == '\n' && ++number == wanted) {
      if (result == FrameResult::Ready) out["content"] = line.data; else out["content"] = "";
      out["lineNum"] = wanted; return Error::Ok;
    }
  }
  if (line.dropping) return Error::TooLarge;
  if (line.size && ++number == wanted) { line.data[line.size] = 0; out["content"] = line.data; out["lineNum"] = wanted; return Error::Ok; }
  return Error::Range;
}
static void taskHeader(JsonDocument &header, const char *name, const char *intro) {
  header["name"] = name; header["intro"] = intro;
  header["schema_version"] = 1; header["gripper_profile"] = mapping::active->name;
  header["generation"] = state.taskGeneration;
}
static bool currentHeader(const JsonDocument &header) {
  return mapping::active && !state.profileRestart &&
    header["schema_version"].is<unsigned>() && header["schema_version"].as<unsigned>() == 1 &&
    header["gripper_profile"] == mapping::active->name &&
    header["generation"].is<uint32_t>() && header["generation"].as<uint32_t>() == state.taskGeneration;
}
Error storageCommand(JsonObjectConst c, JsonDocument &out) {
#define CHECK(expr) do { Error e_ = (expr); if (e_ != Error::Ok) return e_; } while (0)
  int t = c["T"].as<int>();
  if (!state.fsReady) return Error::Io;
  if (t == 601) { out["total"] = LittleFS.totalBytes(); out["free"] = LittleFS.totalBytes() - LittleFS.usedBytes(); return Error::Ok; }
  if (maintenanceBusy()) return Error::Busy;
  if (t == 200) {
    int offset = 0; if (c.containsKey("offset")) CHECK(integerField(c, "offset", 0, 4096, offset));
    File root = LittleFS.open("/"); if (!root || !root.isDirectory()) return Error::Io;
    JsonArray names = out.createNestedArray("files"); unsigned index = 0, added = 0;
    File file = root.openNextFile();
    while (file) {
      if (!file.isDirectory() && file.name()[0] != '.') {
        if (index >= unsigned(offset)) { JsonObject item = names.createNestedObject(); item["name"] = String(file.name()); item["bytes"] = file.size(); ++added; }
        ++index;
      }
      file.close(); if (added == 16) break; file = root.openNextFile();
    }
    out["next"] = index; out["eof"] = added < 16; return Error::Ok;
  }
  const char *name = "boot";
  if (t != 602 && t != 603) CHECK(stringField(c, "name", name, t >= 220 ? 24 : 40));
  char path[50]; bool task = t >= 220;
  if (!makePath(name, task, path, sizeof(path))) return Error::Range;
  if (t == 202 || t == 221 || t == 602) return readFilePage(path, c, out);
  if (task && (!mapping::active || state.profileRestart)) return Error::MaintenanceRequired;
  if (t == 203) return !LittleFS.exists(path) ? Error::NotFound : (LittleFS.remove(path) ? Error::Ok : Error::Io);
  int line = 0; const char *content = ""; char generated[MaxFrame + 1];
  EditKind kind = EditKind::Create;
  if (t == 603 || t == 220) {
    const char *intro = "Mantis boot task"; if (t == 220) CHECK(stringField(c, "intro", intro, 256));
    StaticJsonDocument<512> metadata; taskHeader(metadata, name, intro);
    if (metadata.overflowed() || measureJson(metadata) > MaxFrame) return Error::TooLarge;
    serializeJson(metadata, generated, sizeof(generated)); content = generated;
    kind = t == 603 ? EditKind::Reset : EditKind::Create;
  } else if (!task) {
    if (t == 205 || t == 206 || t == 207 || t == 208) CHECK(integerField(c, "lineNum", 1, 512, line));
    if (t == 207) return readLine(path, line, out);
    if (t != 208) CHECK(stringField(c, "content", content, MaxFrame));
    kind = t == 201 ? EditKind::Create : t == 204 ? EditKind::Append : t == 205 ? EditKind::Insert : t == 206 ? EditKind::Replace : EditKind::DeleteLine;
  } else {
    if (t >= 225) { CHECK(integerField(c, "stepNum", 1, 256, line)); ++line; }
    if (t == 222 || t == 225 || t == 228) {
      CHECK(stringField(c, "step", content, MaxFrame));
      StaticJsonDocument<2048> step;
      if (!singleObjectFrame(content) || deserializeJson(step, content)) return Error::Parse;
      int type; CHECK(integerField(step.as<JsonObjectConst>(), "T", 0, 2000, type));
      if (!taskCommandAllowed(type)) return Error::TaskForbidden;
    } else if (t == 223 || t == 226 || t == 229) {
      int speed, acc = 10; CHECK(integerField(c, "spd", 0, mapping::MaxSpeed, speed));
      if (c.containsKey("acc")) CHECK(integerField(c, "acc", 0, mapping::MaxAcceleration, acc));
      double q[4]; int16_t targets[5]; if (!actualTarget(q) || !mapping::toServos(q, targets)) return Error::StaleState;
      StaticJsonDocument<384> step;
      step["T"] = 102; step["base"] = mapping::recordedRadians(q[0]); step["shoulder"] = mapping::recordedRadians(q[1]); step["elbow"] = mapping::recordedRadians(q[2]); step["hand"] = mapping::recordedRadians(q[3]);
      step["spd"] = speed; step["acc"] = acc; serializeJson(step, generated, sizeof(generated)); content = generated;
    } else if (t == 224 || t == 227 || t == 230) {
      int delayMs; CHECK(integerField(c, "delay", 0, 86400000, delayMs));
      snprintf(generated, sizeof(generated), "{\"T\":111,\"cmd\":%d}", delayMs); content = generated;
    }
    kind = t <= 224 ? EditKind::Append : t <= 227 ? EditKind::Insert : t <= 230 ? EditKind::Replace : EditKind::DeleteLine;
  }
  CHECK(beginEdit(path, kind, line, content, t)); out["accepted"] = true; out["pending"] = true;
  return Error::Ok;
#undef CHECK
}
static void finishTask(TaskPhase phase, Error result) {
  taskFile.close(); stopJog(); state.taskPhase = phase; state.taskError = result;
  if (state.bootTask && state.startup == Startup::Ready && mapping::active) {
    Error torqueResult = Error::Communication;
    for (int attempt = 0; attempt < 3; ++attempt) {
      torqueResult = busTorqueLimit(15, mapping::active->normalTorque, true);
      if (torqueResult != Error::Communication) break;
    }
    if (torqueResult != Error::Ok) {
      state.taskPhase = phase = TaskPhase::Failed; state.taskError = result = torqueResult;
      state.startupPhase = "boot gripper torque";
      latchStartupFailure(15, Fault::Communication);
    }
  }
  event(phase == TaskPhase::Done ? "task_done" : (phase == TaskPhase::Stopped ? "task_stopped" : "task_failed"), result, state.taskStep);
}
static void badTaskFrame(Error error) {
  if (state.taskPhase != TaskPhase::Loading) ++state.taskStep;
  finishTask(TaskPhase::Failed, error);
}
void stopTask() { if (taskActive()) finishTask(TaskPhase::Stopped, Error::Ok); }
Error startTask(const char *name, int times, bool boot, int step) {
  if (!state.fsReady) return Error::Io;
  if (taskActive() || storageBusy()) return Error::Busy;
  if (!mapping::active || state.profileRestart) return Error::MaintenanceRequired;
  if (state.startup != Startup::Ready || state.stopped) return Error::NotReady;
  char path[50]; if (!makePath(name, true, path, sizeof(path))) return Error::Range;
  taskFile = LittleFS.open(path, "r"); if (!taskFile) return Error::NotFound;
  if (taskFile.size() > MaxFileBytes) { taskFile.close(); return Error::TooLarge; }
  snprintf(state.taskName, sizeof(state.taskName), "%s", name);
  state.bootTask = boot; state.taskStep = 0; state.taskError = Error::Ok;
  taskInitialSample = state.snapshot.number;
  state.taskPhase = TaskPhase::Loading; taskLine = LineReceiver(); repeats = times; onlyStep = step;
  event("task_started"); return Error::Ok;
}
void startBootTask() {
  state.bootTask = true; snprintf(state.taskName, sizeof(state.taskName), "boot");
  if (!state.fsReady) { finishTask(TaskPhase::Failed, Error::Io); return; }
  if (!LittleFS.exists("/boot.mission")) {
    File boot = LittleFS.open("/boot.mission", "w");
    StaticJsonDocument<384> header; taskHeader(header, "boot", "Mantis boot task");
    char line[192]; size_t n = serializeJson(header, line, sizeof(line));
    if (!boot || boot.print(line) != n || boot.print("\n") != 1) {
      boot.close(); finishTask(TaskPhase::Failed, Error::Io); return;
    }
    boot.close();
  }
  Error e = startTask("boot", 1, true);
  if (e != Error::Ok) finishTask(TaskPhase::Failed, e);
}
void delayTask(uint32_t duration) {
  taskDelay = duration; taskWaitSince = millis(); state.taskPhase = TaskPhase::Delay;
}
static void handleTaskLine() {
  if (state.taskPhase == TaskPhase::Loading) {
    StaticJsonDocument<768> header;
    if (!singleObjectFrame(taskLine.data) || deserializeJson(header, taskLine.data) || !header["name"].is<const char *>() || !header["intro"].is<const char *>()) {
      finishTask(TaskPhase::Failed, Error::Parse); return;
    }
    if (!currentHeader(header)) { finishTask(TaskPhase::Failed, Error::TaskSchema); return; }
    taskDataOffset = taskFile.position(); state.taskPhase = TaskPhase::Running; return;
  }
  if (++state.taskStep > 256) { finishTask(TaskPhase::Failed, Error::TooLarge); return; }
  if (onlyStep && state.taskStep != onlyStep) return;
  Error result = processTaskFrame(taskLine.data, state.bootTask ? Source::Boot : Source::Task);
  if (result != Error::Ok) { finishTask(TaskPhase::Failed, result); return; }
  // Match baseline joint steps: submit the target, then continue. Timing is an explicit T111 step.
  if (onlyStep && state.taskPhase != TaskPhase::Delay) finishTask(TaskPhase::Done, Error::Ok);
}
void taskTick() {
  if (!taskActive()) return;
  if (state.stopped || state.startup != Startup::Ready) { finishTask(TaskPhase::Stopped, Error::Stopped); return; }
  // Wi-Fi 启动可能使回中快照过期，等待采样器完成一轮新反馈。
  if (state.taskPhase == TaskPhase::Loading && state.snapshot.number == taskInitialSample) return;
  if (state.taskPhase == TaskPhase::Delay) {
    if (uint32_t(millis() - taskWaitSince) < taskDelay) return;
    if (onlyStep) { finishTask(TaskPhase::Done, Error::Ok); return; }
    state.taskPhase = TaskPhase::Running;
  }
  unsigned read = 0;
  while (taskFile.available() && read++ < 128) {
    char c = char(taskFile.read());
    // Empty internal lines are invalid steps; never silently skip them.
    bool emptyLine = c == '\n' && (taskLine.size == 0 || (taskLine.size == 1 && taskLine.data[0] == '\r'));
    FrameResult result = taskLine.push(c);
    if (emptyLine || result == FrameResult::InvalidByte) { badTaskFrame(Error::Parse); return; }
    if (result == FrameResult::TooLong) { badTaskFrame(Error::FrameTooLong); return; }
    if (result == FrameResult::Ready) { handleTaskLine(); return; }
  }
  if (taskFile.available()) return;
  if (taskLine.dropping) { badTaskFrame(taskLine.invalid ? Error::Parse : Error::FrameTooLong); return; }
  if (taskLine.size) { taskLine.data[taskLine.size] = 0; taskLine.size = 0; handleTaskLine(); return; }
  if (state.taskPhase == TaskPhase::Loading) { finishTask(TaskPhase::Failed, Error::Parse); return; }
  if (onlyStep) { finishTask(TaskPhase::Failed, Error::Range); return; }
  if (!state.taskStep || repeats == 1) { finishTask(TaskPhase::Done, Error::Ok); return; }
  if (repeats > 1) --repeats;
  if (!taskFile.seek(taskDataOffset)) { finishTask(TaskPhase::Failed, Error::Io); return; }
  state.taskStep = 0;
}
}
