//! Low-level bindings for the Qhull reentrant C API.

use std::ffi::{c_char, c_int, c_uint, c_void};

/// Qhull coordinate type when built with the default double precision.
#[allow(non_camel_case_types)]
pub type coordT = f64;

/// Qhull boolean type (`unsigned int`).
#[allow(non_camel_case_types)]
pub type boolT = c_uint;

/// Opaque C `FILE` type. Only pointers to this type may be passed to Qhull.
#[allow(non_camel_case_types)]
pub type FILE = c_void;

/// Opaque Qhull state. Its definition is owned by the Qhull headers.
#[repr(C)]
#[allow(non_camel_case_types)]
pub struct qhT {
    _private: [u8; 0],
}

#[allow(non_camel_case_types)]
pub type PFN_qh_zero = unsafe extern "C" fn(qh: *mut qhT, errfile: *mut FILE);

#[allow(non_camel_case_types)]
pub type PFN_qh_new_qhull = unsafe extern "C" fn(
    qh: *mut qhT,
    dim: c_int,
    numpoints: c_int,
    points: *mut coordT,
    ismalloc: boolT,
    qhull_cmd: *mut c_char,
    outfile: *mut FILE,
    errfile: *mut FILE,
) -> c_int;

#[allow(non_camel_case_types)]
pub type PFN_qh_freeqhull = unsafe extern "C" fn(qh: *mut qhT, allmem: boolT);

#[allow(non_camel_case_types)]
pub type PFN_qh_memfreeshort =
    unsafe extern "C" fn(qh: *mut qhT, curlong: *mut c_int, totlong: *mut c_int);

#[allow(non_camel_case_types)]
pub type PFN_qh_qhull = unsafe extern "C" fn(qh: *mut qhT);

#[allow(non_camel_case_types)]
pub type PFN_qh_check_output = unsafe extern "C" fn(qh: *mut qhT);

#[allow(non_camel_case_types)]
pub type PFN_qh_produce_output = unsafe extern "C" fn(qh: *mut qhT);

#[allow(non_camel_case_types)]
pub type PFN_qh_getarea = unsafe extern "C" fn(qh: *mut qhT, facetlist: *mut c_void);
