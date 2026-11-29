#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <libqhull_r.h>
#include <qset_r.h>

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

static int set_size(setT *set) {
    int size = 0;
    if (!set) {
        return 0;
    }
    while (size < set->maxsize && set->e[size].p) {
        size++;
    }
    return size;
}

static int set_has_point(setT *set, pointT *point) {
    int i;
    if (!set) return 0;
    for (i = 0; i < set_size(set); ++i) {
        if ((pointT *)set->e[i].p == point) return 1;
    }
    return 0;
}

static int append_text(char **buffer, size_t *length, size_t *capacity,
                       const char *format, ...) {
    va_list args;
    va_list copy;
    int needed;
    size_t required;

    va_start(args, format);
    va_copy(copy, args);
    needed = vsnprintf(NULL, 0, format, copy);
    va_end(copy);
    if (needed < 0) {
        va_end(args);
        return -1;
    }
    required = (size_t)needed;
    if (*length + required + 1 > *capacity) {
        size_t new_capacity = *capacity ? *capacity * 2 : 4096;
        char *new_buffer;
        while (new_capacity < *length + required + 1) {
            new_capacity *= 2;
        }
        new_buffer = (char *)realloc(*buffer, new_capacity);
        if (!new_buffer) {
            va_end(args);
            return -1;
        }
        *buffer = new_buffer;
        *capacity = new_capacity;
    }
    vsnprintf(*buffer + *length, *capacity - *length, format, args);
    va_end(args);
    *length += required;
    return 0;
}

int qhull_context_read_direct_hull_metadata(qhT *qh, char **data, size_t *length) {
    facetT *facet;
    vertexT *vertex;
    char *buffer = NULL;
    size_t used = 0;
    size_t capacity = 0;
    int facet_count = 0;
    int vertex_count = 0;
    int i;

    vertexT **vertices = NULL;
    facetT **facets = NULL;

    FORALLfacets {
        if (!facet->visible) {
            facet_count++;
        }
    }
    facets = (facetT **)calloc((size_t)facet_count, sizeof(facetT *));
    vertices = (vertexT **)calloc((size_t)qh->num_points, sizeof(vertexT *));
    if (!facets || (qh->num_points > 0 && !vertices)) {
        free(facets);
        free(vertices);
        return -1;
    }

    i = 0;
    FORALLfacets {
        if (!facet->visible) {
            facets[i++] = facet;
        }
    }

    vertex_count = 0;
    for (i = 0; i < facet_count; ++i) {
        int vertex_index;
        int vertices_in_facet = set_size(facets[i]->vertices);
        for (vertex_index = 0; vertex_index < vertices_in_facet; ++vertex_index) {
            vertexT *candidate = (vertexT *)SETelemt_(facets[i]->vertices, vertex_index, vertexT);
            int found = 0;
            int j;
            for (j = 0; j < vertex_count; ++j) {
                if (vertices[j] == candidate) {
                    found = 1;
                    break;
                }
            }
            if (!found) {
                vertices[vertex_count++] = candidate;
            }
        }
    }

    if (append_text(&buffer, &used, &capacity, "%d\n%d\n", qh->hull_dim, vertex_count) != 0)
        goto fail;
    for (i = 0; i < vertex_count; ++i) {
        int coordinate;
        for (coordinate = 0; coordinate < qh->hull_dim; ++coordinate) {
            if (append_text(&buffer, &used, &capacity, "%.17g ", vertices[i]->point[coordinate]) != 0)
                goto fail;
        }
        if (append_text(&buffer, &used, &capacity, "\n") != 0)
            goto fail;
    }

    if (append_text(&buffer, &used, &capacity, "%d\n", facet_count) != 0)
        goto fail;
    for (i = 0; i < facet_count; ++i) {
        int count = set_size(facets[i]->vertices);
        int vertex_index;
        if (append_text(&buffer, &used, &capacity, "%d", count) != 0)
            goto fail;
        for (vertex_index = 0; vertex_index < count; ++vertex_index) {
            vertexT *facet_vertex = (vertexT *)SETelemt_(facets[i]->vertices, vertex_index, vertexT);
            int mapped = -1;
            int j;
            for (j = 0; j < vertex_count; ++j) {
                if (vertices[j] == facet_vertex) {
                    mapped = j;
                    break;
                }
            }
            if (append_text(&buffer, &used, &capacity, " %d", mapped) != 0)
                goto fail;
        }
        if (append_text(&buffer, &used, &capacity, "\n") != 0)
            goto fail;
    }

    for (i = 0; i < facet_count; ++i) {
        int coordinate;
        if (append_text(&buffer, &used, &capacity, "%u ", facets[i]->id) != 0)
            goto fail;
        for (coordinate = 0; coordinate < qh->hull_dim; ++coordinate) {
            if (append_text(&buffer, &used, &capacity, "%.17g ", facets[i]->normal[coordinate]) != 0)
                goto fail;
        }
        if (append_text(&buffer, &used, &capacity, "%.17g\n", facets[i]->offset) != 0)
            goto fail;
    }

    for (i = 0; i < facet_count; ++i) {
        int count = set_size(facets[i]->neighbors);
        int neighbor_index;
        if (append_text(&buffer, &used, &capacity, "%d", count) != 0)
            goto fail;
        for (neighbor_index = 0; neighbor_index < count; ++neighbor_index) {
            facetT *neighbor = (facetT *)SETelemt_(facets[i]->neighbors, neighbor_index, facetT);
            int mapped = -1;
            int j;
            if (neighbor && !neighbor->visible) {
                for (j = 0; j < facet_count; ++j) {
                    if (facets[j] == neighbor) {
                        mapped = j;
                        break;
                    }
                }
            }
            if (mapped < 0) {
                mapped = neighbor ? -(int)neighbor->id : 0;
            }
            if (append_text(&buffer, &used, &capacity, " %d", mapped) != 0)
                goto fail;
        }
        if (append_text(&buffer, &used, &capacity, "\n") != 0)
            goto fail;
    }

    int point_count = qh->num_points;
    if (append_text(&buffer, &used, &capacity, "%d\n", point_count) != 0)
        goto fail;
    for (i = 0; i < point_count; ++i) {
        pointT *point = qh->first_point + i * qh->hull_dim;
        int mapped = -1;
        int j;
        for (j = 0; j < facet_count && mapped < 0; ++j) {
            int k;
            for (k = 0; k < set_size(facets[j]->vertices); ++k) {
                vertexT *vertex = (vertexT *)SETelemt_(facets[j]->vertices, k, vertexT);
                if (vertex && vertex->point == point) {
                    mapped = j;
                    break;
                }
            }
            if (mapped < 0 && set_has_point(facets[j]->coplanarset, point)) mapped = j;
            if (mapped < 0 && set_has_point(facets[j]->outsideset, point)) mapped = j;
        }
        if (mapped < 0) {
            if (append_text(&buffer, &used, &capacity, "0\n") != 0)
                goto fail;
        } else if (append_text(&buffer, &used, &capacity, "1 %d\n", mapped) != 0) {
            goto fail;
        }
    }

    if (append_text(&buffer, &used, &capacity, "%d\n", facet_count) != 0)
        goto fail;
    for (i = 0; i < facet_count; ++i) {
        if (append_text(&buffer, &used, &capacity, "%.17g\n", facets[i]->f.area) != 0)
            goto fail;
    }
    if (append_text(&buffer, &used, &capacity, "%.17g %.17g\n", qh->totarea, qh->totvol) != 0)
        goto fail;

    free(facets);
    free(vertices);
    *data = buffer;
    *length = used;
    return 0;

fail:
    free(buffer);
    free(facets);
    free(vertices);
    return -1;
}

void *qhull_context_facet_list(qhT *qh) {
    return ((qhull_context *)qh)->qh.facet_list;
}

void qhull_context_free_direct_hull_metadata(char *buffer) {
    free(buffer);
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
