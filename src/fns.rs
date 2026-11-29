use crate::{
    QhullError,
    display::LoadingError,
    sys::{self, boolT, coordT},
};
use libloading::Library;
use std::{
    ffi::{CStr, c_char, c_int},
    path::Path,
    sync::Arc,
};

#[derive(Clone, Copy)]
pub struct QhullFunctions {
    pub qh_zero: sys::PFN_qh_zero,
    pub qh_new_qhull: sys::PFN_qh_new_qhull,
    pub qh_freeqhull: sys::PFN_qh_freeqhull,
    pub qh_memfreeshort: sys::PFN_qh_memfreeshort,
    pub qh_qhull: sys::PFN_qh_qhull,
    pub qh_check_output: sys::PFN_qh_check_output,
    pub qh_produce_output: sys::PFN_qh_produce_output,
    pub qh_getarea: sys::PFN_qh_getarea,
}

impl QhullFunctions {
    pub(crate) unsafe fn load_from_library(library: &Library) -> Result<Self, LoadingError> {
        macro_rules! load_sym {
            ($name:literal) => {
                *unsafe { library.get(concat!($name, "\0").as_bytes()) }.map_err(|source| {
                    LoadingError::SymbolLoadFailure {
                        symbol: $name,
                        source,
                    }
                })?
            };
        }

        Ok(Self {
            qh_zero: load_sym!("qh_zero"),
            qh_new_qhull: load_sym!("qh_new_qhull"),
            qh_freeqhull: load_sym!("qh_freeqhull"),
            qh_memfreeshort: load_sym!("qh_memfreeshort"),
            qh_qhull: load_sym!("qh_qhull"),
            qh_check_output: load_sym!("qh_check_output"),
            qh_produce_output: load_sym!("qh_produce_output"),
            qh_getarea: load_sym!("qh_getarea"),
        })
    }
}

#[derive(Debug)]
pub struct QhullLibrary {
    _library: Option<Library>,
    fns: QhullFunctions,
    version: String,
}

impl QhullLibrary {
    /// Loads the Qhull reentrant library from the platform's standard locations.
    ///
    /// # Safety
    ///
    /// The loaded library must be a compatible Qhull reentrant library.
    pub unsafe fn new() -> Result<Arc<Self>, LoadingError> {
        #[cfg(any(target_os = "ios", target_os = "tvos"))]
        {
            unsafe { crate::statically_linked_qhull_library!() }
        }
        #[cfg(not(any(target_os = "ios", target_os = "tvos")))]
        {
            #[cfg(windows)]
            const PATHS: [&str; 2] = ["qhull_r.dll", "libqhull_r.dll"];

            #[cfg(all(unix, not(target_os = "macos")))]
            const PATHS: [&str; 2] = ["libqhull_r.so.8.0", "libqhull_r.so"];

            #[cfg(target_os = "macos")]
            const PATHS: [&str; 4] = [
                "libqhull_r.dylib",
                "libqhull_r.8.0.dylib",
                "/opt/homebrew/lib/libqhull_r.dylib",
                "/usr/local/lib/libqhull_r.dylib",
            ];

            let mut last_error = None;
            for path in PATHS {
                match unsafe { Self::from_path(path) } {
                    Ok(library) => return Ok(library),
                    Err(error) => last_error = Some(error),
                }
            }

            Err(last_error.expect("at least one platform library path is configured"))
        }
    }

    /// Loads Qhull from an explicit shared-library path.
    ///
    /// # Safety
    ///
    /// The library at `path` must expose the expected Qhull reentrant ABI.
    pub unsafe fn from_path(path: impl AsRef<Path>) -> Result<Arc<Self>, LoadingError> {
        let library =
            unsafe { Library::new(path.as_ref()) }.map_err(LoadingError::LibraryLoadFailure)?;
        let fns = unsafe { QhullFunctions::load_from_library(&library) }?;
        let version = unsafe { Self::read_version_from_library(&library) }?;

        Ok(Arc::new(Self {
            _library: Some(library),
            fns,
            version,
        }))
    }

    /// Creates a library handle from function pointers supplied by the caller.
    ///
    /// # Safety
    ///
    /// Function pointers must remain valid for the lifetime of the returned handle,
    /// and `version_cstr` must point to a readable NUL-terminated string or be null.
    pub unsafe fn from_functions(
        fns: QhullFunctions,
        version_cstr: *const c_char,
    ) -> Result<Arc<Self>, LoadingError> {
        let version = if version_cstr.is_null() {
            String::from("unknown")
        } else {
            unsafe { CStr::from_ptr(version_cstr) }
                .to_string_lossy()
                .into_owned()
        };

        Ok(Arc::new(Self {
            _library: None,
            fns,
            version,
        }))
    }

    unsafe fn read_version_from_library(library: &Library) -> Result<String, LoadingError> {
        let symbol =
            unsafe { library.get::<*const c_char>(b"qh_version\0") }.map_err(|source| {
                LoadingError::SymbolLoadFailure {
                    symbol: "qh_version",
                    source,
                }
            })?;

        Ok(unsafe { CStr::from_ptr(*symbol) }
            .to_string_lossy()
            .into_owned())
    }

    #[inline]
    pub fn fns(&self) -> &QhullFunctions {
        &self.fns
    }

    #[inline]
    pub fn version(&self) -> &str {
        &self.version
    }

    /// Calls Qhull's low-level `qh_new_qhull` function.
    ///
    /// # Safety
    ///
    /// All pointers must satisfy Qhull's C API requirements, including a valid
    /// initialized `qhT`, writable coordinates and a NUL-terminated command string.
    pub unsafe fn new_qhull(
        &self,
        qh: *mut sys::qhT,
        dim: c_int,
        numpoints: c_int,
        points: *mut coordT,
        ismalloc: boolT,
        qhull_cmd: *mut c_char,
        outfile: *mut sys::FILE,
        errfile: *mut sys::FILE,
    ) -> Result<(), QhullError> {
        let exitcode = unsafe {
            (self.fns.qh_new_qhull)(
                qh, dim, numpoints, points, ismalloc, qhull_cmd, outfile, errfile,
            )
        };

        if exitcode == 0 {
            Ok(())
        } else {
            Err(QhullError::from_exitcode(exitcode))
        }
    }
}
