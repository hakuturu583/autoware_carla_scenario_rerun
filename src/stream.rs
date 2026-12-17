//! A recording stream that runs on the calling thread, for platforms without
//! threads (Pyodide: Emscripten built without pthreads).
//!
//! Rerun's `RecordingStream` always starts threads -- the chunk batcher, the
//! batcher-to-sink forwarder and, for a file, the file writer -- and fails
//! where `std::thread::spawn` does. This is the part of its API the converter
//! uses (`save`, `memory`, `log`, `log_static`, `send_columns`,
//! `set_time_sequence`, `send_blueprint`, `flush_blocking`), writing every
//! chunk as it comes. There is no batcher: a row logged on its own is a chunk
//! of its own, where the batcher could merge it with others; the converter's
//! recordings are columns and static rows, which it passes through as they
//! are, so they come out with the same chunks. The messages and the file
//! format are Rerun's own (`re_log_encoding::Encoder`, as `FileSink`).
//!
//! It is used on Emscripten (`lib.rs`), and anywhere with the `threadless`
//! feature, which is how the native tests exercise it.

use std::cell::RefCell;
use std::path::Path;
use std::rc::Rc;

use rerun::external::re_build_info::CrateVersion;
use rerun::external::re_log_encoding::{Encoder, EncodingOptions};
use rerun::external::re_log_types::{
    ApplicationId, BlueprintActivationCommand, EntityPath, LogMsg, RecordingId, SetStoreInfo,
    StoreId, StoreInfo, StoreKind, StoreSource,
};
use rerun::log::{Chunk, ChunkComponents, ChunkId, RowId, TimeColumn};
use rerun::{AsComponents, RecordingInfo, SerializedComponentColumn, TimeCell, TimePoint};

/// Why a stream could not be made or written.
pub type StreamError = String;
pub type StreamResult<T> = Result<T, StreamError>;

fn err(e: impl std::fmt::Display) -> StreamError {
    e.to_string()
}

enum Sink {
    File(Encoder<std::io::BufWriter<std::fs::File>>),
    Memory(Rc<RefCell<Vec<LogMsg>>>),
}

/// The messages a [`RecordingStreamBuilder::memory`] stream collected.
pub struct MemorySinkStorage(Rc<RefCell<Vec<LogMsg>>>);

impl MemorySinkStorage {
    /// Takes the messages collected so far.
    pub fn take(&self) -> Vec<LogMsg> {
        std::mem::take(&mut *self.0.borrow_mut())
    }
}

/// See `rerun::RecordingStreamBuilder`.
pub struct RecordingStreamBuilder {
    application_id: ApplicationId,
    recording_id: Option<RecordingId>,
    kind: StoreKind,
}

impl RecordingStreamBuilder {
    pub fn new(application_id: impl Into<ApplicationId>) -> Self {
        Self {
            application_id: application_id.into(),
            recording_id: None,
            kind: StoreKind::Recording,
        }
    }

    pub fn recording_id(mut self, id: impl Into<RecordingId>) -> Self {
        self.recording_id = Some(id.into());
        self
    }

    pub fn blueprint(mut self) -> Self {
        self.kind = StoreKind::Blueprint;
        self
    }

    /// A stream into the `.rrd` file `path`, compressed, with a footer, as
    /// Rerun's `FileSink` writes it.
    pub fn save(self, path: impl AsRef<Path>) -> StreamResult<RecordingStream> {
        let path = path.as_ref();
        let file = std::fs::File::create(path)
            .map_err(|e| format!("failed to create {}: {e}", path.display()))?;
        let encoder = Encoder::new_eager(
            CrateVersion::LOCAL,
            EncodingOptions::PROTOBUF_COMPRESSED,
            std::io::BufWriter::new(file),
        )
        .map_err(err)?;
        self.start(Sink::File(encoder))
    }

    /// A stream that keeps its messages (a blueprint, to send to a recording).
    pub fn memory(self) -> StreamResult<(RecordingStream, MemorySinkStorage)> {
        let buffer = Rc::new(RefCell::new(Vec::new()));
        let rec = self.start(Sink::Memory(buffer.clone()))?;
        Ok((rec, MemorySinkStorage(buffer)))
    }

    fn start(self, sink: Sink) -> StreamResult<RecordingStream> {
        let build = rerun::build_info();
        let store_id = StoreId::new(
            self.kind,
            self.application_id,
            self.recording_id.unwrap_or_else(RecordingId::random),
        );
        let info = StoreInfo::new(
            store_id.clone(),
            StoreSource::RustSdk {
                rustc_version: build.rustc_version.into(),
                llvm_version: build.llvm_version.into(),
            },
        );
        let rec = RecordingStream {
            store_id,
            sink: RefCell::new(sink),
            time: RefCell::new(TimePoint::default()),
            failed: RefCell::new(None),
        };
        rec.record_msg(
            SetStoreInfo {
                row_id: *RowId::new(),
                info,
            }
            .into(),
        )?;
        // A recording's properties, as the SDK's builder sends them.
        if self.kind == StoreKind::Recording {
            rec.log_static(
                EntityPath::properties(),
                &RecordingInfo::new().with_start_time(rerun::components::Timestamp::now()),
            )?;
        }
        Ok(rec)
    }
}

/// See `rerun::RecordingStream`.
pub struct RecordingStream {
    store_id: StoreId,
    sink: RefCell<Sink>,
    time: RefCell<TimePoint>,
    /// `send_blueprint` returns nothing, as the SDK's: its error waits here
    /// for `flush_blocking`.
    failed: RefCell<Option<StreamError>>,
}

impl RecordingStream {
    fn record_msg(&self, msg: LogMsg) -> StreamResult<()> {
        match &mut *self.sink.borrow_mut() {
            Sink::File(encoder) => encoder.append(&msg).map(|_| ()).map_err(err),
            Sink::Memory(buffer) => {
                buffer.borrow_mut().push(msg);
                Ok(())
            }
        }
    }

    fn send_chunk(&self, chunk: Chunk) -> StreamResult<()> {
        let msg = chunk.to_arrow_msg().map_err(err)?;
        self.record_msg(LogMsg::ArrowMsg(self.store_id.clone(), msg))
    }

    fn log_with_static(
        &self,
        path: impl Into<EntityPath>,
        static_: bool,
        archetype: &(impl AsComponents + ?Sized),
    ) -> StreamResult<()> {
        let row_id = RowId::new();
        let timepoint = if static_ {
            TimePoint::default()
        } else {
            // The stream's time, and `log_time`, as the SDK injects it.
            let mut now = self.time.borrow().clone();
            now.insert_cell(rerun::TimelineName::log_time(), TimeCell::timestamp_now());
            now
        };
        let batches = archetype.as_serialized_batches();
        if batches.is_empty() {
            return Ok(());
        }
        let chunk = Chunk::builder(path.into())
            .with_serialized_batches(row_id, timepoint, batches)
            .build()
            .map_err(err)?;
        self.send_chunk(chunk)
    }

    pub fn log(
        &self,
        path: impl Into<EntityPath>,
        archetype: &(impl AsComponents + ?Sized),
    ) -> StreamResult<()> {
        self.log_with_static(path, false, archetype)
    }

    pub fn log_static(
        &self,
        path: impl Into<EntityPath>,
        archetype: &(impl AsComponents + ?Sized),
    ) -> StreamResult<()> {
        self.log_with_static(path, true, archetype)
    }

    pub fn send_columns(
        &self,
        path: impl Into<EntityPath>,
        indexes: impl IntoIterator<Item = TimeColumn>,
        columns: impl IntoIterator<Item = SerializedComponentColumn>,
    ) -> StreamResult<()> {
        let indexes = indexes
            .into_iter()
            .map(|col| (*col.timeline().name(), col))
            .collect();
        let components: ChunkComponents = columns
            .into_iter()
            .map(|column| (column.descriptor, column.list_array))
            .collect();
        let chunk = Chunk::from_auto_row_ids(ChunkId::new(), path.into(), indexes, components)
            .map_err(err)?;
        self.send_chunk(chunk)
    }

    pub fn set_time_sequence(&self, timeline: impl Into<rerun::TimelineName>, sequence: i64) {
        self.time
            .borrow_mut()
            .insert_cell(timeline, TimeCell::from_sequence(sequence));
    }

    /// Appends `blueprint`'s messages, then `activation`.
    pub fn send_blueprint(&self, blueprint: Vec<LogMsg>, activation: BlueprintActivationCommand) {
        let sent = blueprint
            .into_iter()
            .chain(std::iter::once(activation.into()))
            .try_for_each(|msg| self.record_msg(msg));
        if let Err(e) = sent {
            self.failed.borrow_mut().get_or_insert(e);
        }
    }

    /// Ends the file: writes the footer and flushes. Nothing can be logged
    /// after.
    pub fn flush_blocking(&self) -> StreamResult<()> {
        if let Some(e) = self.failed.borrow_mut().take() {
            return Err(e);
        }
        match &mut *self.sink.borrow_mut() {
            Sink::File(encoder) => {
                encoder.finish().map_err(err)?;
                encoder.flush_blocking().map_err(err)
            }
            Sink::Memory(_) => Ok(()),
        }
    }
}
