FROM yashindane/plotter-base:v1

MAINTAINER Yash Indane <yashindane46@gmail.com>

WORKDIR /app

COPY . .

RUN uv sync --frozen

EXPOSE 8000

ENTRYPOINT ["/bin/sh", "-c", "/usr/local/bin/pigpiod && python3 -m uvicorn app:app --host 0.0.0.0 --port 8000"]
