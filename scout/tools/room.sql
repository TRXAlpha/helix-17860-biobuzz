-- The team room: phones put sealed notes here and take the notes of the others. Run once in the SQL editor of a new Supabase project.
-- The phone encrypts everything. The database sees: room = hash of the secret, k = hash of the name, d = sealed text. Nobody can list rooms.
create table if not exists public.rooms (id text primary key, used timestamptz not null default now(), made timestamptz not null default now());
create table if not exists public.items (room text not null references public.rooms on delete cascade, k text not null, at bigint not null, d text not null, seq bigint not null, primary key (room, k));
create index if not exists items_seq on public.items (room, seq);
create sequence if not exists public.item_seq;
alter table public.rooms enable row level security; alter table public.items enable row level security;
revoke all on public.rooms, public.items from anon, authenticated, public; revoke all on sequence public.item_seq from anon, authenticated, public;

-- One call does both: put my new items, get everything after my last seq. The newest `at` wins.
create or replace function public.sync(room text, since bigint, items jsonb) returns jsonb
language plpgsql security definer set search_path = '' as $$
declare r alias for $1; x jsonb; ms bigint := (extract(epoch from clock_timestamp()) * 1000)::bigint; n int; out jsonb;
begin
  if r !~ '^[A-Za-z0-9_-]{43}$' or jsonb_typeof(items) <> 'array' or jsonb_array_length(items) > 200 then raise exception 'bad request'; end if;
  if jsonb_array_length(items) > 0 then
    update public.rooms set used = now() where id = r;
    if not found then
      delete from public.rooms where used < now() - interval '400 days';
      if (select count(*) from public.rooms where made > now() - interval '1 day') >= 40 then raise exception 'too many new rooms today'; end if;
      insert into public.rooms (id) values (r) on conflict do nothing;
    end if;
    perform 1 from public.rooms where id = r for update;                    -- one writer at a time, so that seq grows without holes
    select count(*) into n from public.items i where i.room = r;
    for x in select * from jsonb_array_elements(items) loop
      if x->>'k' !~ '^[A-Za-z0-9_-]{22}$' or length(x->>'d') not between 1 and 4000 or n + 200 > 5000 then raise exception 'bad item'; end if;
      insert into public.items as i (room, k, at, d, seq) values (r, x->>'k', least((x->>'at')::bigint, ms + 60000), x->>'d', nextval('public.item_seq'))
        on conflict on constraint items_pkey do update set at = excluded.at, d = excluded.d, seq = excluded.seq where excluded.at > i.at;
    end loop;
  end if;
  select coalesce(jsonb_agg(jsonb_build_object('k', q.k, 'at', q.at, 'd', q.d, 'seq', q.seq) order by q.seq), '[]') into out
    from (select i.k, i.at, i.d, i.seq from public.items i where i.room = r and i.seq > since order by i.seq limit 500) q;
  return jsonb_build_object('now', ms, 'items', out);
end $$;
revoke all on function public.sync(text, bigint, jsonb) from public, authenticated; grant execute on function public.sync(text, bigint, jsonb) to anon;
