# Multi-stage container build for vector-brain (LAN spatial/voice/autonomy/MCP server)
FROM rust:1-bookworm AS builder
WORKDIR /src
COPY Cargo.toml Cargo.lock ./
COPY crates/ ./crates/
RUN cargo build --release -p vector-brain

FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates && rm -rf /var/lib/apt/lists/*
RUN useradd -m -u 1000 vector
COPY --from=builder /src/target/release/vector-brain /usr/local/bin/vector-brain
USER vector
ENV VECTOR_BIND=0.0.0.0:8765
ENV VECTOR_DATA_DIR=/data
VOLUME ["/data"]
EXPOSE 8765
ENTRYPOINT ["/usr/local/bin/vector-brain"]
