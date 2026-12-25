"""S3, with the old app's keys, URLs and upload record (multer-s3's)."""
import os
import re
import time
from concurrent.futures import ThreadPoolExecutor
from urllib.parse import quote

import boto3

UPLOAD_THREADS = 6
OUTPUT_ORDER = {"json": 0, "png": 1, "glb": 2}  # the frontend reads files by position


def extension(name):
    """getFileExtension from the app's helper.js: text after the last '.'."""
    i = name.rfind(".")
    return name[i + 1:] if i > 0 else ""


def safe_name(original_name):
    """The name the app gave output files: the base name with every
    character other than A-Z, a-z, 0-9 replaced by '_' (per UTF-16 unit)."""
    base, _ = os.path.splitext(os.path.basename(original_name))
    return "".join(c if re.match(r"[A-Za-z0-9]", c) else "_" * (2 if ord(c) > 0xFFFF else 1) for c in base)


def _stamp(fmt):
    return time.strftime(fmt, time.localtime())


class Storage:
    def __init__(self, settings, client=None):
        self.s = settings
        self.s3 = client or boto3.client(
            "s3", region_name=settings.region, aws_access_key_id=settings.aws_access_key_id,
            aws_secret_access_key=settings.aws_secret_access_key, aws_session_token=settings.aws_session_token)

    def _url(self, bucket, key, encode):
        if encode:  # what @aws-sdk/lib-storage reported for uploads
            key = "/".join(quote(part, safe="") for part in key.split("/"))
            bucket = quote(bucket, safe="")
        return f"https://{bucket}.s3.{self.s.region}.amazonaws.com/{key}"

    def upload_input(self, path, original_name, mimetype):
        """Stores the uploaded file as the app's multer-s3 middleware did and
        returns the same record (the frontend keeps it as filesS3Data)."""
        ext = os.path.splitext(original_name)[1]
        base = os.path.basename(original_name)
        base = base[:-len(ext)] if ext and base.endswith(ext) else base
        clean = re.sub(r"[^a-zA-Z0-9._-]", "", os.path.basename(base)) or "upload"
        key = f"{_stamp('%d-%m-%Y')}/{_stamp('%d-%m-%Y_%H_%M_%S')}_{clean}{ext}"
        bucket = self.s.quotation_bucket
        with open(path, "rb") as body:
            head = self.s3.put_object(Bucket=bucket, Key=key, Body=body, ACL="private",
                                      ContentType="application/octet-stream", StorageClass="STANDARD")
        record = {
            "fieldname": "file", "originalname": original_name, "encoding": "7bit", "mimetype": mimetype,
            "size": os.path.getsize(path), "bucket": bucket, "key": key, "acl": "private",
            "contentType": "application/octet-stream", "contentDisposition": None, "contentEncoding": None,
            "storageClass": "STANDARD", "serverSideEncryption": None,
            "location": self._url(bucket, key, encode=True), "etag": head["ETag"],
        }
        if head.get("VersionId"):
            record["versionId"] = head["VersionId"]
        return record

    def download_input(self, key, path):
        self.s3.download_file(self.s.quotation_bucket, key, path)

    def upload_outputs(self, out_dir, name):
        """Uploads the output files in parallel under the app's keys; returns
        quaoarResponseFiles: [{"json": url}, {"png": url}, {"glb": [plain,
        colored, ...]}] (an extension seen twice becomes a list)."""
        folder = f"{_stamp('%d-%m-%Y')}/{int(time.time() * 1000)}_{name}/outputs"
        files = sorted((f for f in os.listdir(out_dir)
                        if f.endswith(".json") or f.lower().startswith(name.lower())),
                       key=lambda f: (OUTPUT_ORDER.get(extension(f), 3), f))
        bucket = self.s.quaoar_bucket
        with ThreadPoolExecutor(UPLOAD_THREADS) as pool:
            for future in [pool.submit(self.s3.upload_file, os.path.join(out_dir, f), bucket, f"{folder}/{f}",
                                       ExtraArgs={"ContentType": "application/octet-stream"})
                           for f in files]:
                future.result()
        out = []
        for f in files:
            ext, url = extension(f), self._url(bucket, f"{folder}/{f}", encode=False)
            entry = next((e for e in out if ext in e), None)
            if entry is None:
                out.append({ext: url})
            elif isinstance(entry[ext], list):
                entry[ext].append(url)
            else:
                entry[ext] = [entry[ext], url]
        return out
