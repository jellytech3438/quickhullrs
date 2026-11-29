/// Creates a Qhull library handle from statically linked Qhull symbols.
#[macro_export]
macro_rules! statically_linked_qhull_library {
    () => {{
        unsafe extern "C" {
            static qh_version: ::std::ffi::c_char;

            fn qh_zero(qh: *mut $crate::ffi::qhT, errfile: *mut $crate::ffi::FILE);
            fn qh_new_qhull(
                qh: *mut $crate::ffi::qhT,
                dim: ::std::ffi::c_int,
                numpoints: ::std::ffi::c_int,
                points: *mut $crate::ffi::coordT,
                ismalloc: $crate::ffi::boolT,
                qhull_cmd: *mut ::std::ffi::c_char,
                outfile: *mut $crate::ffi::FILE,
                errfile: *mut $crate::ffi::FILE,
            ) -> ::std::ffi::c_int;
            fn qh_freeqhull(qh: *mut $crate::ffi::qhT, allmem: $crate::ffi::boolT);
            fn qh_memfreeshort(
                qh: *mut $crate::ffi::qhT,
                curlong: *mut ::std::ffi::c_int,
                totlong: *mut ::std::ffi::c_int,
            );
            fn qh_qhull(qh: *mut $crate::ffi::qhT);
            fn qh_check_output(qh: *mut $crate::ffi::qhT);
            fn qh_produce_output(qh: *mut $crate::ffi::qhT);
            fn qh_getarea(qh: *mut $crate::ffi::qhT, facetlist: *mut ::std::ffi::c_void);
        }

        let fns = $crate::QhullFunctions {
            qh_zero,
            qh_new_qhull,
            qh_freeqhull,
            qh_memfreeshort,
            qh_qhull,
            qh_check_output,
            qh_produce_output,
            qh_getarea,
        };

        $crate::QhullLibrary::from_functions(fns, &raw const qh_version)
    }};
}
