#include <stdio.h>
#include <stdlib.h>
#include <libqhull_r.h>

typedef struct {
    qhT qh;
    FILE *outfile;
    FILE *errfile;
} qhull_context;

qhT *qhull_context_create(void) {
    qhull_context *context = (qhull_context *)calloc(1, sizeof(qhull_context));
    if (!context) {
        return NULL;
    }

    context->outfile = tmpfile();
    context->errfile = tmpfile();
    if (!context->outfile || !context->errfile) {
        if (context->outfile) {
            fclose(context->outfile);
        }
        if (context->errfile) {
            fclose(context->errfile);
        }
        free(context);
        return NULL;
    }

    return &context->qh;
}

FILE *qhull_context_outfile(qhT *qh) {
    return ((qhull_context *)qh)->outfile;
}

FILE *qhull_context_errfile(qhT *qh) {
    return ((qhull_context *)qh)->errfile;
}

static int read_stream(FILE *stream, char **data, size_t *length) {
    long file_length;
    size_t bytes_read;
    char *buffer;

    if (fflush(stream) != 0 || fseek(stream, 0, SEEK_END) != 0) {
        return -1;
    }
    file_length = ftell(stream);
    if (file_length < 0 || fseek(stream, 0, SEEK_SET) != 0) {
        return -1;
    }

    buffer = (char *)malloc((size_t)file_length + 1);
    if (!buffer) {
        return -1;
    }

    bytes_read = fread(buffer, 1, (size_t)file_length, stream);
    if (bytes_read != (size_t)file_length) {
        free(buffer);
        return -1;
    }

    buffer[bytes_read] = '\0';
    *data = buffer;
    *length = bytes_read;
    return 0;
}

int qhull_context_read_output(qhT *qh, char **data, size_t *length) {
    return read_stream(((qhull_context *)qh)->outfile, data, length);
}

int qhull_context_read_error(qhT *qh, char **data, size_t *length) {
    return read_stream(((qhull_context *)qh)->errfile, data, length);
}

void *qhull_context_facet_list(qhT *qh) {
    return ((qhull_context *)qh)->qh.facet_list;
}

int qhull_context_read_area_volume(qhT *qh, double *area, double *volume) {
    qhull_context *context = (qhull_context *)qh;
    if (!context->qh.hasAreaVolume) {
        return -1;
    }
    *area = context->qh.totarea;
    *volume = context->qh.totvol;
    return 0;
}

void qhull_context_free_buffer(char *buffer) {
    free(buffer);
}

void qhull_context_destroy(qhT *qh) {
    qhull_context *context = (qhull_context *)qh;
    if (!context) {
        return;
    }
    fclose(context->outfile);
    fclose(context->errfile);
    free(context);
}
